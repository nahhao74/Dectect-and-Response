from __future__ import annotations

import argparse
import csv
import gzip
import json
import multiprocessing
import os
import sys
import tempfile
from collections import defaultdict
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np

from aura_data_acquisition.common import load_yaml, package_share, write_json

from .evaluate_varx import _load_models
from .interfaces import AuraInput, FlightModeXY
from .mode_manager import ModeManager, load_mode_manager_config
from .varx import VarxModel


DETECTOR_WARMUP_SECONDS = 1.0
CLEAR_SAMPLES = 10
DETECTOR_HISTORY_SAMPLES = 20
PERSISTENT_CUSUM_DECAY = 0.98
CAUSAL_BASELINE_ALPHA = 0.01
CAUSAL_BASELINE_CLEAR_SAMPLES = 10
LABEL_BOUNDARY_TOLERANCE_SECONDS = 0.03
DIAGNOSTIC_ATTRIBUTES = (
    "residual",
    "persistent_evidence",
    "effort_change",
    "residual_rate",
    "acceleration",
    "causal_attitude_shift",
    "command_acceleration",
    "position_error",
    "velocity_error",
    "control_effort",
    "controller_acceleration",
)
DEFAULT_ACCEPTANCE = {
    "max_false_alarms_per_hour": 6.0,
    "min_event_recall": 0.80,
    "min_gust_recall": 0.80,
    "max_gust_latency_median_ms": 20.0,
    "min_precision": 0.80,
    "min_sample_recall": 0.80,
    "min_f1": 0.80,
    "max_missed_strong_events": 0,
}


@dataclass(frozen=True, slots=True)
class DetectorSample:
    time_s: float
    residual: np.ndarray
    persistent_evidence: np.ndarray
    acceleration: np.ndarray
    wind_active: bool
    disturbance_class: str
    wind_level: str
    reference_transition: bool
    command_acceleration: np.ndarray
    position_error: np.ndarray
    velocity_error: np.ndarray
    attitude: np.ndarray
    causal_attitude_shift: np.ndarray
    source_vehicle: str
    control_effort: np.ndarray
    controller_acceleration: np.ndarray
    scenario_id: str = ""
    event_start_time_s: float | None = None
    effort_change: np.ndarray | None = None
    residual_rate: np.ndarray | None = None
    fast_residual: np.ndarray | None = None


@dataclass(frozen=True, slots=True)
class FastSample:
    time_s: float
    imu_acceleration: np.ndarray
    imu_acceleration_change: np.ndarray
    wind_active: bool
    disturbance_class: str
    wind_level: str
    reference_transition: bool
    source_vehicle: str
    scenario_id: str
    event_start_time_s: float | None
    persistent_score: np.ndarray | None = None


@dataclass(frozen=True, slots=True)
class DetectorConfig:
    mahalanobis_low_threshold: float
    mahalanobis_high_threshold: float
    cusum_kappa: float
    cusum_threshold: float
    cusum_clip: float
    acceleration_threshold: float
    persistent_cusum_threshold: float
    persistent_cusum_enabled: bool
    transition_scale: float
    suspect_enabled: bool
    effort_change_threshold: float = sys.float_info.max


_TUNE_WORKER_SEQUENCES: list[list[DetectorSample]] | None = None
_TUNE_WORKER_ACCEPTANCE: dict[str, float | int] | None = None


def _init_tune_worker(
    sequences: list[list[DetectorSample]],
    acceptance: dict[str, float | int],
) -> None:
    global _TUNE_WORKER_SEQUENCES, _TUNE_WORKER_ACCEPTANCE
    _TUNE_WORKER_SEQUENCES = sequences
    _TUNE_WORKER_ACCEPTANCE = acceptance


def _evaluate_tune_candidate(
    config: DetectorConfig,
) -> tuple[DetectorConfig, dict[str, Any]]:
    assert _TUNE_WORKER_SEQUENCES is not None
    assert _TUNE_WORKER_ACCEPTANCE is not None
    return config, _evaluate(
        _TUNE_WORKER_SEQUENCES, config, _TUNE_WORKER_ACCEPTANCE,
    )


def _evaluate_candidates(
    sequences: list[list[DetectorSample]],
    configs: list[DetectorConfig],
    acceptance: dict[str, float | int],
    workers: int | None = None,
) -> list[tuple[DetectorConfig, dict[str, Any]]]:
    if workers is None:
        available = len(os.sched_getaffinity(0))
        workers = min(4, available, len(configs))
        if sum(map(len, sequences)) < 10_000:
            workers = 1
    if workers <= 1:
        return [
            (config, _evaluate(sequences, config, acceptance))
            for config in configs
        ]
    chunk_size = max(1, len(configs) // (workers * 8))
    with multiprocessing.get_context("fork").Pool(
        workers,
        initializer=_init_tune_worker,
        initargs=(sequences, acceptance),
    ) as pool:
        return pool.map(_evaluate_tune_candidate, configs, chunk_size)


def tune_detector(
    dataset_root: Path,
    artifacts_dir: Path,
    model_config_path: Path,
    selected_mode: FlightModeXY | None = None,
    ablation_only: bool = False,
    replay_only: bool = False,
) -> dict[str, Any]:
    if ablation_only and replay_only:
        raise ValueError("choose either fast ablation or two-rate replay")
    if ablation_only and selected_mode is None:
        raise ValueError("fast ablation requires --mode")
    if replay_only and selected_mode is None:
        raise ValueError("replay requires --mode")
    training = json.loads(
        (artifacts_dir / "reports" / "varx_training_report.json").read_text(encoding="utf-8")
    )
    models = _load_models(artifacts_dir, training)
    mode_config = load_mode_manager_config(model_config_path)
    acceptance = _acceptance_config(model_config_path)
    nominal = _residual_sequences(
        dataset_root / "train" / "aura_control.csv.gz", models, mode_config,
        {"01_hover_nominal", "02_moving_nominal"},
    )
    validation = _residual_sequences(
        dataset_root / "validation" / "aura_control.csv.gz", models, mode_config,
    )
    holdout = _residual_sequences(
        dataset_root / "test" / "aura_control.csv.gz", models, mode_config,
    )

    report: dict[str, Any] = {
        "status": "AURA_DETECTOR_BASELINE_PASS",
        "architecture": "HOVER_ONE_STEP_AND_MOVING_20_STEP_VARX_RESIDUAL_CUSUM",
        "detector_history_samples": DETECTOR_HISTORY_SAMPLES,
        "calibration": "all_train_nominal_profiles",
        "evidence_diagnostics_use": "report_only_not_used_for_tuning",
        "diagnostic_candidates": list(DIAGNOSTIC_ATTRIBUTES),
        "suspect_state": False,
        "acceptance": acceptance,
        "mode_scope": selected_mode.value if selected_mode else "ALL",
        "modes": {},
    }
    configs: dict[FlightModeXY, DetectorConfig] = {}
    validation_by_mode: dict[FlightModeXY, list[list[DetectorSample]]] = {}
    holdout_by_mode: dict[FlightModeXY, list[list[DetectorSample]]] = {}
    modes = (selected_mode,) if selected_mode else tuple(FlightModeXY)
    for mode in modes:
        action = "ablation" if ablation_only else "replay" if replay_only else "tuning"
        print(f"AURA detector {action} {mode.value}...", file=sys.stderr, flush=True)
        whitener = _fit_whitener(nominal[mode], "residual")
        persistent_whitener = _fit_whitener(nominal[mode], "persistent_evidence")
        acceleration_whitener = _fit_whitener(nominal[mode], "acceleration")
        diagnostic_whiteners = {
            attribute: _fit_whitener(nominal[mode], attribute)
            for attribute in (
                "command_acceleration", "position_error", "velocity_error",
                "control_effort", "controller_acceleration",
            )
        }
        if mode is FlightModeXY.MOVING:
            diagnostic_whiteners["fast_residual"] = _fit_whitener(
                nominal[mode], "fast_residual",
            )
        diagnostic_whiteners["effort_change"] = _fit_whitener(
            nominal[mode], "effort_change", exclude_transitions=True,
        )
        diagnostic_whiteners["residual_rate"] = _fit_whitener(
            nominal[mode], "residual_rate", exclude_transitions=True,
        )
        raw_causal_nominal = _with_causal_attitude(
            nominal[mode], (np.zeros(2), np.eye(2)), None,
        )
        causal_attitude_whitener = _fit_whitener(
            raw_causal_nominal, "causal_attitude_shift",
        )
        unfrozen_nominal = _with_causal_attitude(
            nominal[mode], causal_attitude_whitener, None,
        )
        causal_freeze_threshold = max(
            float(np.quantile([
                float(sample.causal_attitude_shift @ sample.causal_attitude_shift)
                for sequence in unfrozen_nominal for sample in sequence
            ], 0.999)),
            float(np.finfo(float).eps),
        )
        nominal_causal = _with_causal_attitude(
            nominal[mode], causal_attitude_whitener, causal_freeze_threshold,
        )
        validation_causal = _with_causal_attitude(
            validation[mode], causal_attitude_whitener, causal_freeze_threshold,
        )
        holdout_causal = _with_causal_attitude(
            holdout[mode], causal_attitude_whitener, causal_freeze_threshold,
        )
        nominal_z = _whiten(
            nominal_causal, whitener, persistent_whitener, acceleration_whitener,
            diagnostic_whiteners,
        )
        validation_z = _whiten(
            validation_causal, whitener, persistent_whitener, acceleration_whitener,
            diagnostic_whiteners,
        )
        holdout_z = _whiten(
            holdout_causal, whitener, persistent_whitener, acceleration_whitener,
            diagnostic_whiteners,
        )
        if replay_only:
            report["modes"][mode.value] = {
                "two_rate_replay": (
                    _hover_two_rate_replay(
                        dataset_root, validation_z, holdout_z, acceptance,
                    )
                    if mode is FlightModeXY.HOVER
                    else _moving_fast_replay(dataset_root, acceptance)
                ),
            }
            continue
        if ablation_only:
            imu_nominal = _imu_sequences(
                dataset_root / "train" / "aura_imu.csv.gz",
                dataset_root / "train" / "aura_control.csv.gz",
                mode, {
                    "01_hover_nominal"
                    if mode is FlightModeXY.HOVER else "02_moving_nominal"
                },
            )
            imu_validation = _imu_sequences(
                dataset_root / "validation" / "aura_imu.csv.gz",
                dataset_root / "validation" / "aura_control.csv.gz", mode,
            )
            imu_holdout = _imu_sequences(
                dataset_root / "test" / "aura_imu.csv.gz",
                dataset_root / "test" / "aura_control.csv.gz", mode,
            )
            imu_ablation = {}
            for attribute in ("imu_acceleration", "imu_acceleration_change"):
                imu_whitener = _fit_whitener(
                    imu_nominal, attribute, exclude_transitions=True,
                )
                validation_fast = _whiten_fast(
                    imu_validation, attribute, imu_whitener,
                )
                holdout_fast = _whiten_fast(
                    imu_holdout, attribute, imu_whitener,
                )
                imu_ablation[attribute] = _fast_branch_ablation(
                    validation_fast, holdout_fast,
                    attribute, ignore_transitions=True,
                )
                if (
                    mode is FlightModeXY.MOVING
                    and attribute == "imu_acceleration_change"
                ):
                    imu_ablation[f"{attribute}_2_of_3"] = _fast_branch_ablation(
                        validation_fast, holdout_fast, attribute,
                        ignore_transitions=True, confirmation=(2, 3),
                    )
            fast_branch_ablation = {
                "residual": _fast_branch_ablation(
                    validation_z, holdout_z, "residual",
                    transition_scale=4.0,
                ),
                "effort_change": _fast_branch_ablation(
                    validation_z, holdout_z, "effort_change",
                    ignore_transitions=True,
                ),
                "acceleration": _fast_branch_ablation(
                    validation_z, holdout_z, "acceleration",
                    ignore_transitions=True,
                ),
                "residual_rate": _fast_branch_ablation(
                    validation_z, holdout_z, "residual_rate",
                    ignore_transitions=True,
                ),
            }
            if mode is FlightModeXY.MOVING:
                fast_branch_ablation["fast_residual"] = _fast_branch_ablation(
                    validation_z, holdout_z, "fast_residual",
                    transition_scale=4.0,
                )
            report["modes"][mode.value] = {
                "fast_branch_ablation": fast_branch_ablation,
                "imu_fast_branch_ablation": imu_ablation,
                "evidence_diagnostics": {
                    "validation": _evidence_diagnostics(validation_z),
                    "test": _evidence_diagnostics(holdout_z),
                },
            }
            continue
        config, validation_metrics = _tune_mode(
            validation_z, nominal_z,
            allow_persistent=mode is FlightModeXY.HOVER,
            acceptance=acceptance,
        )
        configs[mode] = config
        validation_by_mode[mode] = validation_z
        holdout_by_mode[mode] = holdout_z
        holdout_metrics = _evaluate(holdout_z, config, acceptance)
        mode_pass = bool(validation_metrics["pass"] and holdout_metrics["pass"])
        report["modes"][mode.value] = {
            "pass": mode_pass,
            "persistent_evidence": (
                "attitude_setpoint_effort_shift" if mode is FlightModeXY.HOVER
                else "controller_acceleration_minus_command_acceleration"
            ),
            "evidence_diagnostics": {
                "validation": _evidence_diagnostics(validation_z),
                "test": _evidence_diagnostics(holdout_z),
            },
            "causal_attitude_baseline": {
                "alpha": CAUSAL_BASELINE_ALPHA,
                "freeze_threshold": causal_freeze_threshold,
                "clear_samples": CAUSAL_BASELINE_CLEAR_SAMPLES,
                "calibration_quantile": 0.999,
            },
            "config": {
                "mahalanobis_low_threshold": config.mahalanobis_low_threshold,
                "mahalanobis_high_threshold": config.mahalanobis_high_threshold,
                "cusum_kappa": config.cusum_kappa,
                "cusum_threshold": config.cusum_threshold,
                "cusum_clip": config.cusum_clip,
                "acceleration_threshold": config.acceleration_threshold,
                "persistent_cusum_threshold": config.persistent_cusum_threshold,
                "persistent_cusum_enabled": config.persistent_cusum_enabled,
                "transition_scale": config.transition_scale,
                "suspect_enabled": config.suspect_enabled,
                "effort_change_threshold": config.effort_change_threshold,
            },
            "whitener": {
                "residual_mean": whitener[0].tolist(),
                "residual_cholesky": whitener[1].tolist(),
                "persistent_evidence_mean": persistent_whitener[0].tolist(),
                "persistent_evidence_cholesky": persistent_whitener[1].tolist(),
                "acceleration_mean": acceleration_whitener[0].tolist(),
                "acceleration_cholesky": acceleration_whitener[1].tolist(),
                "causal_attitude_shift_mean": causal_attitude_whitener[0].tolist(),
                "causal_attitude_shift_cholesky": causal_attitude_whitener[1].tolist(),
                "diagnostic": {
                    attribute: {
                        "mean": value[0].tolist(),
                        "cholesky": value[1].tolist(),
                    }
                    for attribute, value in diagnostic_whiteners.items()
                },
            },
            "validation": validation_metrics,
            "test": holdout_metrics,
        }
    report["event_metrics_scope"] = (
        "global_vehicle_scenario_across_selected_modes"
    )
    if ablation_only or replay_only:
        report["status"] = (
            f"AURA_{selected_mode.value}_FAST_ABLATION_COMPLETE"
            if ablation_only
            else f"AURA_{selected_mode.value}_TWO_RATE_REPLAY_COMPLETE"
        )
        return report
    report["validation"] = _evaluate_modes(
        validation_by_mode, configs, acceptance,
    )
    report["test"] = _evaluate_modes(holdout_by_mode, configs, acceptance)
    if not report["validation"]["pass"] or not report["test"]["pass"]:
        report["status"] = "AURA_DETECTOR_BASELINE_FAIL"
    report["suspect_state"] = any(
        item["config"]["suspect_enabled"] for item in report["modes"].values()
    )
    return report


def _acceptance_config(path: Path) -> dict[str, float | int]:
    values = dict(DEFAULT_ACCEPTANCE)
    values.update(load_yaml(path).get("detector_acceptance", {}))
    if (
        float(values["max_false_alarms_per_hour"]) <= 0
        or float(values["max_gust_latency_median_ms"]) < 0
        or int(values["max_missed_strong_events"]) < 0
        or any(
            not 0.0 <= float(values[key]) <= 1.0
            for key in (
                "min_event_recall", "min_gust_recall", "min_precision",
                "min_sample_recall", "min_f1",
            )
        )
    ):
        raise ValueError("invalid detector_acceptance configuration")
    return values


def _residual_sequences(
    path: Path,
    models: dict[FlightModeXY, VarxModel],
    mode_config: Any,
    allowed_stages: set[str] | None = None,
    required_modes: set[FlightModeXY] | None = None,
) -> dict[FlightModeXY, list[list[DetectorSample]]]:
    groups: dict[tuple[str, str, str], list[dict[str, str]]] = defaultdict(list)
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        required = {
            "source_vehicle", "flight_id", "scenario_id", "record_time_s", "aura_stage",
            "aura_usable", "aura_wind_active_label", "disturbance_class", "aura_wind_level",
            "vx_ref_body_flu_m_s", "vy_ref_body_flu_m_s", "vx_meas_body_flu_m_s",
            "vy_meas_body_flu_m_s", "actuator_telemetry_fresh", "allocator_hard_saturation",
            "accel_tracking_residual_body_x_m_s2", "accel_tracking_residual_body_y_m_s2",
            "residual_rate_body_x_m_s3", "residual_rate_body_y_m_s3",
            "reference_transition_active",
            "roll_rad", "pitch_rad",
            "command_accel_body_x_m_s2", "command_accel_body_y_m_s2",
            "position_hold_error_body_x_m", "position_hold_error_body_y_m",
            "velocity_error_body_x_m_s", "velocity_error_body_y_m_s",
            "vehicle_attitude_setpoint_roll_rad",
            "vehicle_attitude_setpoint_pitch_rad",
            "vehicle_local_position_setpoint_accel_body_x_m_s2",
            "vehicle_local_position_setpoint_accel_body_y_m_s2",
        }
        missing = sorted(required - set(reader.fieldnames or []))
        if missing:
            raise ValueError(f"missing detector columns in {path}: {missing}")
        for row in reader:
            if allowed_stages and row["aura_stage"] not in allowed_stages:
                continue
            groups[(row["source_vehicle"], row["flight_id"], row["scenario_id"])].append(row)

    output = {mode: [] for mode in FlightModeXY}
    for rows in groups.values():
        rows.sort(key=lambda row: float(row["record_time_s"]))
        event_start_time_s = next((
            float(row["record_time_s"])
            for index, row in enumerate(rows)
            if row["aura_wind_active_label"] == "1"
            and (index == 0 or rows[index - 1]["aura_wind_active_label"] != "1")
        ), None)
        _append_residual_segments(
            rows, output, models, mode_config, event_start_time_s,
        )
    required = required_modes or set(FlightModeXY)
    if any(not output[mode] for mode in required):
        missing = [mode.value for mode in required if not output[mode]]
        raise ValueError(f"no detector residual sequences for modes: {missing}")
    return output


def _imu_sequences(
    imu_path: Path,
    control_path: Path,
    mode: FlightModeXY,
    allowed_stages: set[str] | None = None,
) -> list[list[FastSample]]:
    labels: dict[tuple[str, str], list[tuple[Any, ...]]] = defaultdict(list)
    with gzip.open(control_path, "rt", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        required = {
            "flight_id", "scenario_id", "record_time_s", "aura_stage", "aura_mode",
            "aura_wind_active_label", "disturbance_class", "aura_wind_level",
            "reference_transition_active", "source_vehicle", "aura_usable",
        }
        missing = sorted(required - set(reader.fieldnames or []))
        if missing:
            raise ValueError(f"missing IMU label columns in {control_path}: {missing}")
        for row in reader:
            if row["aura_mode"] != mode.value:
                continue
            if allowed_stages and row["aura_stage"] not in allowed_stages:
                continue
            try:
                labels[(row["flight_id"], row["scenario_id"])].append((
                    float(row["record_time_s"]),
                    row["aura_wind_active_label"] == "1",
                    row["disturbance_class"], row["aura_wind_level"],
                    row["reference_transition_active"] == "1",
                    row["source_vehicle"], row["aura_usable"] == "1",
                ))
            except (TypeError, ValueError):
                continue
    label_index = {
        key: (np.asarray([item[0] for item in values]), values)
        for key, values in labels.items()
    }
    event_starts = {
        key: next((item[0] for item in values if item[1]), None)
        for key, values in labels.items()
    }
    groups: dict[tuple[str, str], list[FastSample]] = defaultdict(list)
    previous: dict[tuple[str, str], tuple[float, np.ndarray]] = {}
    with gzip.open(imu_path, "rt", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        required = {
            "flight_id", "scenario_id", "record_time_s", "aura_stage", "aura_mode",
            "accel_x_m_s2", "accel_y_m_s2",
        }
        missing = sorted(required - set(reader.fieldnames or []))
        if missing:
            raise ValueError(f"missing IMU columns in {imu_path}: {missing}")
        for row in reader:
            if row["aura_mode"] != mode.value:
                continue
            if allowed_stages and row["aura_stage"] not in allowed_stages:
                continue
            key = (row["flight_id"], row["scenario_id"])
            indexed = label_index.get(key)
            if indexed is None:
                continue
            try:
                time_s = float(row["record_time_s"])
                acceleration = np.asarray([
                    float(row["accel_x_m_s2"]), float(row["accel_y_m_s2"]),
                ])
            except (TypeError, ValueError):
                continue
            if not np.isfinite([time_s, *acceleration]).all():
                continue
            times, values = indexed
            index = int(np.searchsorted(times, time_s, side="right")) - 1
            if index < 0 or time_s - times[index] > 0.03 or not values[index][6]:
                continue
            old = previous.get(key)
            change = (
                acceleration - old[1]
                if old is not None and 0.0 < time_s - old[0] <= 0.02
                else np.zeros(2)
            )
            previous[key] = time_s, acceleration
            groups[key].append(FastSample(
                time_s, acceleration, change, values[index][1], values[index][2],
                values[index][3], values[index][4], values[index][5], key[1],
                event_starts[key],
            ))
    return [sequence for sequence in groups.values() if sequence]


def _append_residual_segments(
    rows: list[dict[str, str]],
    output: dict[FlightModeXY, list[list[DetectorSample]]],
    models: dict[FlightModeXY, VarxModel],
    mode_config: Any,
    event_start_time_s: float | None = None,
) -> None:
    manager = ModeManager(mode_config)
    y_history: list[np.ndarray] = []
    u_history: list[np.ndarray] = []
    active_mode: FlightModeXY | None = None
    segment: list[DetectorSample] = []
    previous_time: float | None = None
    mode_start_time: float | None = None
    control_effort_baseline: np.ndarray | None = None
    previous_effort: np.ndarray | None = None

    def flush() -> None:
        nonlocal segment
        if active_mode is not None and segment:
            output[active_mode].append(segment)
        segment = []

    for row in rows:
        try:
            time_s = float(row["record_time_s"])
            y = np.asarray([
                float(row["vx_meas_body_flu_m_s"]), float(row["vy_meas_body_flu_m_s"]),
            ])
            u = np.asarray([
                float(row["vx_ref_body_flu_m_s"]), float(row["vy_ref_body_flu_m_s"]),
            ])
            acceleration = np.asarray([
                float(row["accel_tracking_residual_body_x_m_s2"]),
                float(row["accel_tracking_residual_body_y_m_s2"]),
            ])
            residual_rate = np.asarray([
                float(row["residual_rate_body_x_m_s3"]),
                float(row["residual_rate_body_y_m_s3"]),
            ])
            attitude = np.asarray([
                float(row["roll_rad"]), float(row["pitch_rad"]),
            ])
            command_acceleration = np.asarray([
                float(row["command_accel_body_x_m_s2"]),
                float(row["command_accel_body_y_m_s2"]),
            ])
            position_error = np.asarray([
                float(row["position_hold_error_body_x_m"]),
                float(row["position_hold_error_body_y_m"]),
            ])
            velocity_error = np.asarray([
                float(row["velocity_error_body_x_m_s"]),
                float(row["velocity_error_body_y_m_s"]),
            ])
            control_effort = np.asarray([
                float(row["vehicle_attitude_setpoint_roll_rad"]),
                float(row["vehicle_attitude_setpoint_pitch_rad"]),
            ])
            controller_acceleration = np.asarray([
                float(row["vehicle_local_position_setpoint_accel_body_x_m_s2"]),
                float(row["vehicle_local_position_setpoint_accel_body_y_m_s2"]),
            ])
        except (TypeError, ValueError):
            flush()
            y_history, u_history, previous_time = [], [], None
            active_mode, mode_start_time = None, None
            control_effort_baseline = previous_effort = None
            manager = ModeManager(mode_config)
            continue
        valid = (
            np.isfinite([
                time_s, *y, *u, *acceleration, *residual_rate, *attitude,
                *command_acceleration, *position_error, *velocity_error,
                *control_effort, *controller_acceleration,
            ]).all()
            and row["aura_usable"] == "1"
            and row["actuator_telemetry_fresh"] == "1"
            and row["allocator_hard_saturation"] == "0"
            and (previous_time is None or 0.0 < time_s - previous_time <= 0.03)
        )
        if not valid:
            flush()
            y_history, u_history, previous_time = [], [], None
            active_mode, mode_start_time = None, None
            control_effort_baseline = previous_effort = None
            manager = ModeManager(mode_config)
            continue

        mode = manager.update(AuraInput(
            timestamp_us=int(time_s * 1e6), sample_is_new=True, command_valid=True,
            vx_ref_body_flu_m_s=float(u[0]), vy_ref_body_flu_m_s=float(u[1]),
            vx_meas_body_flu_m_s=float(y[0]), vy_meas_body_flu_m_s=float(y[1]),
            roll_rad=float(attitude[0]), pitch_rad=float(attitude[1]),
            yaw_rad=0.0, thrust=0.0,
        ))
        if active_mode is None or mode is not active_mode:
            flush()
            mode_start_time = time_s
            control_effort_baseline = _persistent_effort(
                mode, control_effort, command_acceleration,
                controller_acceleration,
            ).copy()
            previous_effort = control_effort_baseline.copy()
        active_mode = mode
        assert control_effort_baseline is not None
        persistent_effort = _persistent_effort(
            mode, control_effort, command_acceleration,
            controller_acceleration,
        )
        effort_change = (
            np.zeros(2) if previous_effort is None
            else persistent_effort - previous_effort
        )
        previous_effort = persistent_effort.copy()
        if (
            mode_start_time is not None
            and time_s - mode_start_time < DETECTOR_WARMUP_SECONDS
        ):
            control_effort_baseline += 0.05 * (
                persistent_effort - control_effort_baseline
            )
        model = models[mode]
        minimum_history = DETECTOR_HISTORY_SAMPLES + max(
            model.config.na, model.config.nb,
        )
        if len(y_history) >= minimum_history:
            y_lags = np.asarray(y_history[-model.config.na:][::-1])
            u_lags = None
            if model.config.include_inputs:
                previous_inputs = u_history[-model.config.nb:][::-1] if model.config.nb else []
                u_lags = np.asarray([u, *previous_inputs])
            fast_residual = None
            if mode is FlightModeXY.HOVER:
                prediction = model.predict(y_lags, u_lags)
            else:
                fast_residual = y - model.predict(y_lags, u_lags)
                prediction = _rolling_prediction(
                    model, y_history, u_history, u,
                    DETECTOR_HISTORY_SAMPLES,
                )
            persistent_evidence = persistent_effort - control_effort_baseline
            if mode_start_time is not None and time_s - mode_start_time >= DETECTOR_WARMUP_SECONDS:
                segment.append(DetectorSample(
                    time_s, y - prediction, persistent_evidence, acceleration,
                    row["aura_wind_active_label"] == "1",
                    row["disturbance_class"], row["aura_wind_level"],
                    row["reference_transition_active"] == "1",
                    command_acceleration, position_error, velocity_error,
                    attitude, np.zeros(2), row["source_vehicle"],
                    control_effort, controller_acceleration, row["scenario_id"],
                    event_start_time_s, effort_change, residual_rate,
                    fast_residual,
                ))
        y_history.append(y)
        u_history.append(u)
        previous_time = time_s
    flush()


def _persistent_effort(
    mode: FlightModeXY,
    control_effort: np.ndarray,
    command_acceleration: np.ndarray,
    controller_acceleration: np.ndarray,
) -> np.ndarray:
    if mode is FlightModeXY.HOVER:
        return control_effort
    return controller_acceleration - command_acceleration


def _rolling_prediction(
    model: VarxModel,
    y_history: list[np.ndarray],
    u_history: list[np.ndarray],
    current_input: np.ndarray,
    horizon: int,
) -> np.ndarray:
    start = len(y_history) - horizon + 1
    predicted = [value.copy() for value in y_history[:start]]
    inputs = [*u_history, current_input]
    for index in range(start, len(y_history) + 1):
        y_lags = np.asarray(predicted[-model.config.na:][::-1])
        u_lags = None
        if model.config.include_inputs:
            u_lags = np.asarray(
                inputs[index - model.config.nb:index + 1][::-1],
            )
        predicted.append(model.predict(y_lags, u_lags))
    return predicted[-1]


def _fit_whitener(
    sequences: list[list[DetectorSample]], attribute: str, *,
    exclude_transitions: bool = False,
) -> tuple[np.ndarray, np.ndarray]:
    residuals = np.vstack([
        _attribute(sample, attribute)
        for sequence in sequences for sample in sequence
        if not sample.wind_active
        and (not exclude_transitions or not sample.reference_transition)
    ])
    mean = residuals.mean(axis=0)
    covariance = np.cov(residuals, rowvar=False)
    epsilon = max(float(np.trace(covariance)) * 1e-9, 1e-12)
    return mean, np.linalg.cholesky(covariance + epsilon * np.eye(2))


def _with_causal_attitude(
    sequences: list[list[DetectorSample]],
    whitener: tuple[np.ndarray, np.ndarray],
    freeze_threshold: float | None,
) -> list[list[DetectorSample]]:
    _, cholesky = whitener
    output: list[list[DetectorSample]] = []
    for sequence in sequences:
        if not sequence:
            continue
        baseline = sequence[0].attitude.copy()
        frozen = False
        clear_count = 0
        transformed: list[DetectorSample] = []
        for sample in sequence:
            shift = np.linalg.solve(cholesky, sample.attitude - baseline)
            score = float(shift @ shift)
            if freeze_threshold is not None and not frozen and score >= freeze_threshold:
                frozen = True
            if frozen:
                clear_count = clear_count + 1 if score < 0.25 * freeze_threshold else 0
                if clear_count >= CAUSAL_BASELINE_CLEAR_SAMPLES:
                    frozen = False
                    clear_count = 0
            if not frozen:
                baseline += CAUSAL_BASELINE_ALPHA * (sample.attitude - baseline)
            transformed.append(replace(sample, causal_attitude_shift=shift))
        output.append(transformed)
    return output


def _whiten(
    sequences: list[list[DetectorSample]],
    whitener: tuple[np.ndarray, np.ndarray],
    persistent_whitener: tuple[np.ndarray, np.ndarray],
    acceleration_whitener: tuple[np.ndarray, np.ndarray],
    diagnostic_whiteners: dict[str, tuple[np.ndarray, np.ndarray]],
) -> list[list[DetectorSample]]:
    mean, cholesky = whitener
    persistent_mean, persistent_cholesky = persistent_whitener
    acceleration_mean, acceleration_cholesky = acceleration_whitener
    return [[
        replace(
            sample,
            residual=np.linalg.solve(cholesky, sample.residual - mean),
            persistent_evidence=np.linalg.solve(
                persistent_cholesky,
                sample.persistent_evidence - persistent_mean,
            ),
            acceleration=np.linalg.solve(
                acceleration_cholesky, sample.acceleration - acceleration_mean,
            ),
            **{
                attribute: np.linalg.solve(
                    value[1], _attribute(sample, attribute) - value[0],
                )
                for attribute, value in diagnostic_whiteners.items()
            },
        )
        for sample in sequence
    ] for sequence in sequences]


def _whiten_fast(
    sequences: list[list[FastSample]],
    attribute: str,
    whitener: tuple[np.ndarray, np.ndarray],
) -> list[list[FastSample]]:
    mean, cholesky = whitener
    return [[
        replace(
            sample,
            **{attribute: np.linalg.solve(
                cholesky, _attribute(sample, attribute) - mean,
            )},
        )
        for sample in sequence
    ] for sequence in sequences]


def _attribute(sample: DetectorSample | FastSample, attribute: str) -> np.ndarray:
    value = getattr(sample, attribute)
    return np.zeros(2) if value is None else value


def _fast_score(
    sample: DetectorSample, attribute: str, transition_scale: float,
    ignore_transitions: bool,
) -> float:
    if ignore_transitions and sample.reference_transition:
        return -float("inf")
    value = _attribute(sample, attribute)
    score = float(value @ value)
    return score / transition_scale if sample.reference_transition else score


def _fast_branch_ablation(
    validation: list[list[DetectorSample]],
    holdout: list[list[DetectorSample]],
    attribute: str,
    *,
    transition_scale: float = 1.0,
    ignore_transitions: bool = False,
    confirmation: tuple[int, int] = (1, 1),
) -> dict[str, Any]:
    thresholds, summary = _fast_threshold_summary(
        validation, attribute, transition_scale, ignore_transitions,
        confirmation,
    )
    operating_points = {}
    for budget in (1.0, 2.0, 4.0, 6.0):
        allowed = np.flatnonzero(summary["false_alarms_per_hour"] <= budget)
        selected = max(allowed, key=lambda index: (
            summary["gust_recall_20ms"][index],
            summary["gust_recall"][index],
            summary["event_recall"][index],
            -summary["missed_strong_events"][index],
            summary["precision"][index],
            summary["sample_recall"][index],
            thresholds[index],
        ))
        threshold = float(thresholds[selected])
        operating_points[f"{int(budget)}_per_hour"] = {
            "threshold": threshold,
            "validation": _fast_branch_metrics(
                validation, attribute, threshold, transition_scale,
                ignore_transitions, confirmation,
            ),
            "test": _fast_branch_metrics(
                holdout, attribute, threshold, transition_scale,
                ignore_transitions, confirmation,
            ),
        }
    return {
        "attribute": attribute,
        "transition_policy": (
            "ignored" if ignore_transitions else f"score_divided_by_{transition_scale:g}"
        ),
        "threshold_candidates": int(thresholds.size),
        "confirmation": f"{confirmation[0]}_of_{confirmation[1]}",
        "operating_points": operating_points,
    }


def _fast_threshold_summary(
    sequences: list[list[DetectorSample]], attribute: str,
    transition_scale: float, ignore_transitions: bool,
    confirmation: tuple[int, int] = (1, 1),
) -> tuple[np.ndarray, dict[str, np.ndarray]]:
    scored = [
        _confirmed_scores([
            _fast_score(sample, attribute, transition_scale, ignore_transitions)
            for sample in sequence
        ], confirmation)
        for sequence in sequences
    ]
    finite = np.asarray([
        score for sequence in scored for score in sequence if np.isfinite(score)
    ])
    thresholds = np.unique(finite)
    thresholds = np.append(thresholds, np.nextafter(thresholds[-1], np.inf))
    nominal_scores = np.asarray([
        score
        for sequence, scores in zip(sequences, scored)
        for sample, score in zip(sequence, scores)
        if not sample.wind_active and np.isfinite(score)
    ])
    wind_scores = np.asarray([
        score
        for sequence, scores in zip(sequences, scored)
        for sample, score in zip(sequence, scores)
        if sample.wind_active and np.isfinite(score)
    ])
    wind_sample_count = sum(
        sample.wind_active for sequence in sequences for sample in sequence
    )
    false_alarm_events = _fast_false_alarm_counts(
        sequences, scored, thresholds,
    )
    nominal_seconds = sum(
        sample.time_s - sequence[index - 1].time_s
        for sequence in sequences
        for index, sample in enumerate(sequence)
        if index and not sequence[index - 1].wind_active and not sample.wind_active
    )
    event_maxima: list[float] = []
    gust_maxima: list[float] = []
    gust_20ms_maxima: list[float] = []
    strong_maxima: list[float] = []
    events: dict[tuple[str, str], list[tuple[DetectorSample, float]]] = defaultdict(list)
    for sequence, scores in zip(sequences, scored):
        for sample, score in zip(sequence, scores):
            if sample.wind_active:
                events[(sample.source_vehicle, sample.scenario_id)].append((sample, score))
    for values in events.values():
        values.sort(key=lambda item: item[0].time_s)
        maximum = max(score for _, score in values)
        event_maxima.append(maximum)
        if any(sample.wind_level == "strong" for sample, _ in values):
            strong_maxima.append(maximum)
        if "gust" in values[0][0].disturbance_class:
            gust_maxima.append(maximum)
            start = min(
                (sample.event_start_time_s for sample, _ in values
                 if sample.event_start_time_s is not None),
                default=values[0][0].time_s,
            )
            gust_20ms_maxima.append(max(
                (score for sample, score in values if sample.time_s - start <= 0.020001),
                default=-float("inf"),
            ))

    def count_above(values: list[float] | np.ndarray) -> np.ndarray:
        ordered = np.sort(np.asarray(values, dtype=float))
        return ordered.size - np.searchsorted(ordered, thresholds, side="left")

    true_samples = count_above(wind_scores)
    false_samples = count_above(nominal_scores)
    detected_events = count_above(event_maxima)
    detected_gusts = count_above(gust_maxima)
    detected_gusts_20ms = count_above(gust_20ms_maxima)
    detected_strong = count_above(strong_maxima)
    precision = true_samples / np.maximum(1, true_samples + false_samples)
    return thresholds, {
        "false_alarms_per_hour": false_alarm_events * 3600.0 / max(nominal_seconds, 1e-12),
        "event_recall": detected_events / max(1, len(event_maxima)),
        "gust_recall": detected_gusts / max(1, len(gust_maxima)),
        "gust_recall_20ms": detected_gusts_20ms / max(1, len(gust_maxima)),
        "missed_strong_events": len(strong_maxima) - detected_strong,
        "precision": precision,
        "sample_recall": true_samples / max(1, wind_sample_count),
    }


def _fast_false_alarm_counts(
    sequences: list[list[DetectorSample]], scores: list[list[float]],
    thresholds: np.ndarray,
) -> np.ndarray:
    starts = np.zeros(thresholds.size + 1, dtype=np.int64)
    for sequence, sequence_scores in zip(sequences, scores):
        previous = -float("inf")
        for sample, score in zip(sequence, sequence_scores):
            if not sample.wind_active and np.isfinite(score) and score > previous:
                low = np.searchsorted(thresholds, previous, side="right")
                high = np.searchsorted(thresholds, score, side="right")
                starts[low] += 1
                starts[high] -= 1
            previous = score
    return np.cumsum(starts[:-1])


def _fast_branch_metrics(
    sequences: list[list[DetectorSample]], attribute: str, threshold: float,
    transition_scale: float, ignore_transitions: bool,
    confirmation: tuple[int, int] = (1, 1),
) -> dict[str, Any]:
    alarm_sequences = []
    coverage: list[float] = []
    fragments = 0
    for sequence in sequences:
        scores = _confirmed_scores([
            _fast_score(sample, attribute, transition_scale, ignore_transitions)
            for sample in sequence
        ], confirmation)
        alarms = [score >= threshold for score in scores]
        alarm_sequences.append((sequence, alarms))
        active_alarms = [
            alarm for sample, alarm in zip(sequence, alarms) if sample.wind_active
        ]
        if active_alarms:
            coverage.append(sum(active_alarms) / len(active_alarms))
            fragments += sum(
                alarm and (index == 0 or not active_alarms[index - 1])
                for index, alarm in enumerate(active_alarms)
            )
    metrics = _evaluate_alarm_sequences(alarm_sequences)
    metrics["event_coverage_median"] = float(np.median(coverage)) if coverage else 0.0
    metrics["alarm_fragments_in_events"] = fragments
    metrics["gust_recall_20ms"] = _gust_recall_within(
        alarm_sequences, 0.020001,
    )
    return metrics


def _confirmed_scores(
    scores: list[float],
    confirmation: tuple[int, int],
) -> list[float]:
    required, window = confirmation
    if not 1 <= required <= window:
        raise ValueError("confirmation must satisfy 1 <= required <= window")
    if required == window == 1:
        return scores
    confirmed = []
    for index in range(len(scores)):
        recent = scores[max(0, index - window + 1):index + 1]
        confirmed.append(
            sorted(recent, reverse=True)[required - 1]
            if len(recent) >= required else -float("inf")
        )
    return confirmed


def _gust_recall_within(
    alarm_sequences: list[tuple[list[DetectorSample], list[bool]]],
    maximum_delay_s: float,
) -> float:
    events: dict[tuple[str, str], list[tuple[DetectorSample, bool]]] = defaultdict(list)
    for sequence, alarms in alarm_sequences:
        for sample, alarm in zip(sequence, alarms):
            if sample.wind_active and "gust" in sample.disturbance_class:
                events[(sample.source_vehicle, sample.scenario_id)].append((sample, alarm))
    detected = 0
    for values in events.values():
        start = min(
            (sample.event_start_time_s for sample, _ in values
             if sample.event_start_time_s is not None),
            default=min(sample.time_s for sample, _ in values),
        )
        detected += any(
            alarm and sample.time_s - start <= maximum_delay_s
            for sample, alarm in values
        )
    return detected / max(1, len(events))


def _persistent_trace_sequences(
    sequences: list[list[DetectorSample]],
    kappa: float,
    decay: float,
    clip: float,
) -> list[list[FastSample]]:
    output: list[list[FastSample]] = []
    for sequence in sequences:
        level = 0.0
        trace: list[FastSample] = []
        for sample in sequence:
            evidence = min(float(np.linalg.norm(sample.persistent_evidence)), clip)
            level = max(0.0, decay * level + evidence - kappa)
            trace.append(FastSample(
                sample.time_s, np.zeros(2), np.zeros(2), sample.wind_active,
                sample.disturbance_class, sample.wind_level,
                sample.reference_transition, sample.source_vehicle,
                sample.scenario_id, sample.event_start_time_s,
                np.asarray((level ** 0.5, 0.0)),
            ))
        output.append(trace)
    return output


def _persistent_operating_point(
    validation: list[list[FastSample]],
    budget: float = 6.0,
) -> dict[str, Any]:
    thresholds, summary = _fast_threshold_summary(
        validation, "persistent_score", 1.0, False,
    )
    allowed = np.flatnonzero(summary["false_alarms_per_hour"] <= budget)
    selected = max(allowed, key=lambda index: (
        summary["event_recall"][index],
        -summary["missed_strong_events"][index],
        summary["sample_recall"][index],
        summary["precision"][index],
        thresholds[index],
    ))
    threshold = float(thresholds[selected])
    return {
        "threshold": threshold,
        "validation": _fast_branch_metrics(
            validation, "persistent_score", threshold, 1.0, False,
        ),
    }


def _two_rate_alarm_sequences(
    control: list[list[FastSample]],
    imu: list[list[FastSample]],
    fast_threshold: float,
    persistent_threshold: float,
    clear_dwell_s: float,
    confirmation: tuple[int, int] = (1, 1),
    transition_scale: float = float("inf"),
) -> list[tuple[list[FastSample], list[bool]]]:
    controls: dict[tuple[str, str], list[FastSample]] = defaultdict(list)
    for sequence in control:
        for sample in sequence:
            controls[(sample.source_vehicle, sample.scenario_id)].append(sample)
    for sequence in controls.values():
        sequence.sort(key=lambda sample: sample.time_s)

    output: list[tuple[list[FastSample], list[bool]]] = []
    for sequence in imu:
        if not sequence:
            continue
        key = (sequence[0].source_vehicle, sequence[0].scenario_id)
        control_sequence = controls.get(key, [])
        control_index = 0
        persistent_score = 0.0
        wind_active = False
        last_evidence_time = -float("inf")
        alarms: list[bool] = []
        raw_scores = []
        for sample in sequence:
            score = float(
                sample.imu_acceleration_change
                @ sample.imu_acceleration_change
            )
            if sample.reference_transition:
                score = (
                    score / transition_scale
                    if np.isfinite(transition_scale)
                    else -float("inf")
                )
            raw_scores.append(score)
        fast_scores = _confirmed_scores(raw_scores, confirmation)
        for sample, fast_score in zip(sequence, fast_scores):
            while (
                control_index < len(control_sequence)
                and control_sequence[control_index].time_s <= sample.time_s
            ):
                value = _attribute(
                    control_sequence[control_index], "persistent_score",
                )
                persistent_score = float(value @ value)
                if wind_active and persistent_score >= persistent_threshold:
                    last_evidence_time = control_sequence[control_index].time_s
                control_index += 1
            if fast_score >= fast_threshold:
                wind_active = True
                last_evidence_time = sample.time_s
            elif (
                wind_active
                and sample.time_s - last_evidence_time >= clear_dwell_s
                and persistent_score < persistent_threshold
            ):
                wind_active = False
            alarms.append(wind_active)
        output.append((sequence, alarms))
    return output


def _expand_event_boundaries(
    sequences: list[list[FastSample]], tolerance_s: float,
) -> list[list[FastSample]]:
    output: list[list[FastSample]] = []
    level_order = {"calm": 0, "weak": 1, "medium": 2, "strong": 3}
    for sequence in sequences:
        active = [sample for sample in sequence if sample.wind_active]
        if not active:
            output.append(sequence)
            continue
        start = min(sample.time_s for sample in active)
        end = max(sample.time_s for sample in active)
        level = max(active, key=lambda sample: level_order.get(sample.wind_level, -1)).wind_level
        output.append([
            replace(
                sample,
                wind_active=True,
                wind_level=level,
            )
            if start - tolerance_s <= sample.time_s <= end + tolerance_s
            else sample
            for sample in sequence
        ])
    return output


def _two_rate_metrics(
    alarm_sequences: list[tuple[list[FastSample], list[bool]]],
    acceptance: dict[str, float | int],
) -> dict[str, Any]:
    raw = _evaluate_alarm_sequences(alarm_sequences, acceptance)
    adjusted_samples = _expand_event_boundaries(
        [sequence for sequence, _ in alarm_sequences],
        LABEL_BOUNDARY_TOLERANCE_SECONDS,
    )
    adjusted = _evaluate_alarm_sequences([
        (sequence, alarms)
        for sequence, (_, alarms) in zip(adjusted_samples, alarm_sequences)
    ], acceptance)
    return {"raw": raw, "boundary_adjusted": adjusted}


def _hover_two_rate_replay(
    dataset_root: Path,
    validation: list[list[DetectorSample]],
    holdout: list[list[DetectorSample]],
    acceptance: dict[str, float | int],
) -> dict[str, Any]:
    mode = FlightModeXY.HOVER
    imu_nominal = _imu_sequences(
        dataset_root / "train" / "aura_imu.csv.gz",
        dataset_root / "train" / "aura_control.csv.gz",
        mode, {"01_hover_nominal"},
    )
    imu_validation = _imu_sequences(
        dataset_root / "validation" / "aura_imu.csv.gz",
        dataset_root / "validation" / "aura_control.csv.gz", mode,
    )
    imu_holdout = _imu_sequences(
        dataset_root / "test" / "aura_imu.csv.gz",
        dataset_root / "test" / "aura_control.csv.gz", mode,
    )
    imu_whitener = _fit_whitener(
        imu_nominal, "imu_acceleration_change", exclude_transitions=True,
    )
    validation_imu_z = _whiten_fast(
        imu_validation, "imu_acceleration_change", imu_whitener,
    )
    holdout_imu_z = _whiten_fast(
        imu_holdout, "imu_acceleration_change", imu_whitener,
    )
    fast_ablation = _fast_branch_ablation(
        validation_imu_z, holdout_imu_z, "imu_acceleration_change",
        ignore_transitions=True,
    )
    fast_threshold = fast_ablation["operating_points"]["1_per_hour"]["threshold"]

    candidates: list[dict[str, Any]] = []
    for decay in (0.95, 0.98, 0.995):
        for kappa in (0.1, 0.25, 0.5):
            validation_trace = _persistent_trace_sequences(validation, kappa, decay, 3.0)
            persistent = _persistent_operating_point(validation_trace)
            for clear_dwell_s in (0.05, 0.10, 0.15):
                validation_alarm = _two_rate_alarm_sequences(
                    validation_trace, validation_imu_z, fast_threshold,
                    persistent["threshold"], clear_dwell_s,
                )
                validation_metrics = _two_rate_metrics(validation_alarm, acceptance)
                candidates.append({
                    "config": {
                        "fast_threshold": fast_threshold,
                        "persistent_decay": decay,
                        "persistent_kappa": kappa,
                        "persistent_clip": 3.0,
                        "persistent_threshold": persistent["threshold"],
                        "clear_dwell_s": clear_dwell_s,
                    },
                    "persistent_validation": persistent["validation"],
                    "validation": validation_metrics,
                })
    feasible = [item for item in candidates if item["validation"]["raw"]["pass"]]
    pool = feasible or candidates
    selected = min(pool, key=lambda item: (
        0.0 if item["validation"]["raw"]["pass"] else _constraint_violation(
            item["validation"]["raw"], acceptance,
        ),
        item["validation"]["raw"]["gust_latency_median_ms"],
        -item["validation"]["raw"]["f1"],
    ))
    config = selected["config"]
    holdout_trace = _persistent_trace_sequences(
        holdout, config["persistent_kappa"], config["persistent_decay"],
        config["persistent_clip"],
    )
    holdout_alarm = _two_rate_alarm_sequences(
        holdout_trace, holdout_imu_z,
        config["fast_threshold"], config["persistent_threshold"],
        config["clear_dwell_s"],
    )
    selected["holdout"] = _two_rate_metrics(holdout_alarm, acceptance)
    selected["selection_status"] = (
        "feasible" if feasible else "diagnostic_no_feasible_candidate"
    )
    return {
        "pass": bool(
            selected["validation"]["raw"]["pass"]
            and selected["holdout"]["boundary_adjusted"]["pass"]
        ),
        "raw_holdout_pass": selected["holdout"]["raw"]["pass"],
        "boundary_tolerance_ms": LABEL_BOUNDARY_TOLERANCE_SECONDS * 1000.0,
        "candidate_count": len(candidates),
        "imu_change_whitener": {
            "mean": imu_whitener[0].tolist(),
            "cholesky": imu_whitener[1].tolist(),
        },
        "fast_ablation": fast_ablation,
        "selected": selected,
    }


def _moving_fast_replay(
    dataset_root: Path,
    acceptance: dict[str, float | int],
) -> dict[str, Any]:
    mode = FlightModeXY.MOVING
    imu_nominal = _imu_sequences(
        dataset_root / "train" / "aura_imu.csv.gz",
        dataset_root / "train" / "aura_control.csv.gz",
        mode, {"02_moving_nominal"},
    )
    imu_validation = _imu_sequences(
        dataset_root / "validation" / "aura_imu.csv.gz",
        dataset_root / "validation" / "aura_control.csv.gz", mode,
    )
    imu_holdout = _imu_sequences(
        dataset_root / "test" / "aura_imu.csv.gz",
        dataset_root / "test" / "aura_control.csv.gz", mode,
    )
    whitener = _fit_whitener(
        imu_nominal, "imu_acceleration_change", exclude_transitions=True,
    )
    validation_z = _whiten_fast(
        imu_validation, "imu_acceleration_change", whitener,
    )
    holdout_z = _whiten_fast(
        imu_holdout, "imu_acceleration_change", whitener,
    )
    ablation = _fast_branch_ablation(
        validation_z, holdout_z, "imu_acceleration_change",
        ignore_transitions=True, confirmation=(2, 3),
    )
    threshold = ablation["operating_points"]["1_per_hour"]["threshold"]
    candidates = []
    transition_scale = 2.0
    for clear_dwell_s in (0.60, 0.70, 0.80, 1.0):
        metrics = _two_rate_metrics(
            _two_rate_alarm_sequences(
                [], validation_z, threshold, float("inf"), clear_dwell_s,
                confirmation=(2, 3), transition_scale=transition_scale,
            ),
            acceptance,
        )
        candidates.append({
            "config": {
                "fast_threshold": threshold,
                "confirmation": "2_of_3",
                "clear_dwell_s": clear_dwell_s,
                "transition_scale": transition_scale,
            },
            "validation": metrics,
        })
    feasible = [
        candidate for candidate in candidates
        if candidate["validation"]["raw"]["pass"]
    ]
    selected = min(feasible or candidates, key=lambda candidate: (
        0.0 if candidate["validation"]["raw"]["pass"]
        else _constraint_violation(candidate["validation"]["raw"], acceptance),
        candidate["config"]["clear_dwell_s"],
    ))
    config = selected["config"]
    selected["holdout"] = _two_rate_metrics(
        _two_rate_alarm_sequences(
            [], holdout_z, config["fast_threshold"], float("inf"),
            config["clear_dwell_s"], confirmation=(2, 3),
            transition_scale=config["transition_scale"],
        ),
        acceptance,
    )
    return {
        "pass": bool(
            selected["validation"]["raw"]["pass"]
            and selected["holdout"]["raw"]["pass"]
        ),
        "selection_status": (
            "feasible" if feasible else "diagnostic_no_feasible_candidate"
        ),
        "candidate_count": len(candidates),
        "imu_change_whitener": {
            "mean": whitener[0].tolist(),
            "cholesky": whitener[1].tolist(),
        },
        "fast_ablation": ablation,
        "selected": selected,
    }


def _whiten_persistent(
    sequences: list[list[DetectorSample]],
    whitener: tuple[np.ndarray, np.ndarray],
) -> list[list[DetectorSample]]:
    mean, cholesky = whitener
    return [[
        replace(
            sample,
            persistent_evidence=np.linalg.solve(
                cholesky, sample.persistent_evidence - mean,
            ),
        )
        for sample in sequence
    ] for sequence in sequences]


def validate_hover_shadow(
    campaign_root: Path,
    reference_dataset_root: Path,
    artifacts_dir: Path,
    frozen_report_path: Path,
    model_config_path: Path,
    collection_config_path: Path,
    signal_map_path: Path,
    scenario_dir: Path,
) -> dict[str, Any]:
    frozen = json.loads(frozen_report_path.read_text(encoding="utf-8"))
    replay = frozen["modes"]["HOVER"]["two_rate_replay"]
    if not replay.get("pass"):
        raise ValueError("frozen HOVER replay is not development PASS")
    config = replay["selected"]["config"]
    training = json.loads(
        (artifacts_dir / "reports" / "varx_training_report.json").read_text(
            encoding="utf-8",
        )
    )
    models = _load_models(artifacts_dir, training)
    mode_config = load_mode_manager_config(model_config_path)
    acceptance = _acceptance_config(model_config_path)
    mode = FlightModeXY.HOVER

    nominal = _residual_sequences(
        reference_dataset_root / "train" / "aura_control.csv.gz",
        models, mode_config, {"01_hover_nominal", "02_moving_nominal"},
    )[mode]
    persistent_whitener = _fit_whitener(nominal, "persistent_evidence")

    from aura_data_acquisition.dataset_merge import build_dataset
    with tempfile.TemporaryDirectory(prefix="aura_hover_shadow_") as temp:
        dataset_root = Path(temp) / "dataset"
        build_dataset(
            campaign_root, dataset_root, collection_config_path,
            signal_map_path, scenario_dir, overwrite=True,
        )
        control = _residual_sequences(
            dataset_root / "validation" / "aura_control.csv.gz",
            models, mode_config, required_modes={mode},
        )[mode]
        control_z = _whiten_persistent(control, persistent_whitener)
        imu = _imu_sequences(
            dataset_root / "validation" / "aura_imu.csv.gz",
            dataset_root / "validation" / "aura_control.csv.gz", mode,
        )
        imu_whitener = (
            np.asarray(replay["imu_change_whitener"]["mean"], dtype=float),
            np.asarray(replay["imu_change_whitener"]["cholesky"], dtype=float),
        )
        imu_z = _whiten_fast(
            imu, "imu_acceleration_change", imu_whitener,
        )
        persistent_trace = _persistent_trace_sequences(
            control_z, float(config["persistent_kappa"]),
            float(config["persistent_decay"]), float(config["persistent_clip"]),
        )
        alarms = _two_rate_alarm_sequences(
            persistent_trace, imu_z, float(config["fast_threshold"]),
            float(config["persistent_threshold"]), float(config["clear_dwell_s"]),
        )
        metrics = _two_rate_metrics(alarms, acceptance)

    return {
        "status": (
            "AURA_HOVER_GAZEBO_SHADOW_PASS"
            if metrics["boundary_adjusted"]["pass"]
            else "AURA_HOVER_GAZEBO_SHADOW_FAIL"
        ),
        "pass": metrics["boundary_adjusted"]["pass"],
        "raw_pass": metrics["raw"]["pass"],
        "campaign_root": str(campaign_root),
        "frozen_report": str(frozen_report_path),
        "frozen_config": config,
        "boundary_tolerance_ms": LABEL_BOUNDARY_TOLERANCE_SECONDS * 1000.0,
        "persistent_whitener": {
            "mean": persistent_whitener[0].tolist(),
            "cholesky": persistent_whitener[1].tolist(),
        },
        "metrics": metrics,
    }


def validate_moving_shadow(
    campaign_root: Path,
    frozen_report_path: Path,
    model_config_path: Path,
    collection_config_path: Path,
    signal_map_path: Path,
    scenario_dir: Path,
) -> dict[str, Any]:
    frozen = json.loads(frozen_report_path.read_text(encoding="utf-8"))
    replay = frozen["modes"]["MOVING"]["two_rate_replay"]
    if not replay.get("pass"):
        raise ValueError("frozen MOVING replay is not development PASS")
    config = replay["selected"]["config"]
    if config.get("confirmation") != "2_of_3":
        raise ValueError("frozen MOVING replay is not 2-of-3")
    acceptance = _acceptance_config(model_config_path)
    mode = FlightModeXY.MOVING

    from aura_data_acquisition.dataset_merge import build_dataset
    with tempfile.TemporaryDirectory(prefix="aura_moving_shadow_") as temp:
        dataset_root = Path(temp) / "dataset"
        build_dataset(
            campaign_root, dataset_root, collection_config_path,
            signal_map_path, scenario_dir, overwrite=True,
        )
        imu = _imu_sequences(
            dataset_root / "validation" / "aura_imu.csv.gz",
            dataset_root / "validation" / "aura_control.csv.gz", mode,
        )
        whitener = (
            np.asarray(replay["imu_change_whitener"]["mean"], dtype=float),
            np.asarray(replay["imu_change_whitener"]["cholesky"], dtype=float),
        )
        imu_z = _whiten_fast(
            imu, "imu_acceleration_change", whitener,
        )
        alarms = _two_rate_alarm_sequences(
            [], imu_z, float(config["fast_threshold"]), float("inf"),
            float(config["clear_dwell_s"]), confirmation=(2, 3),
            transition_scale=float(config["transition_scale"]),
        )
        metrics = _two_rate_metrics(alarms, acceptance)

    passed = bool(metrics["boundary_adjusted"]["pass"])
    return {
        "status": (
            "AURA_MOVING_GAZEBO_SHADOW_PASS"
            if passed else "AURA_MOVING_GAZEBO_SHADOW_FAIL"
        ),
        "pass": passed,
        "raw_pass": metrics["raw"]["pass"],
        "campaign_root": str(campaign_root),
        "frozen_report": str(frozen_report_path),
        "frozen_config": config,
        "boundary_tolerance_ms": LABEL_BOUNDARY_TOLERANCE_SECONDS * 1000.0,
        "metrics": metrics,
    }


def _tune_mode(
    sequences: list[list[DetectorSample]],
    calibration_sequences: list[list[DetectorSample]] | None = None,
    *,
    allow_persistent: bool = True,
    acceptance: dict[str, float | int] = DEFAULT_ACCEPTANCE,
) -> tuple[DetectorConfig, dict[str, Any]]:
    calibration = calibration_sequences or sequences
    nominal_scores = np.asarray([
        float(sample.residual @ sample.residual)
        for sample in _pre_event_nominal_samples(calibration)
    ])
    if not len(nominal_scores):
        raise ValueError("calibration has no nominal detector samples")
    nominal_acceleration = np.asarray([
        float(sample.acceleration @ sample.acceleration)
        for sample in _pre_event_nominal_samples(calibration)
    ])
    nominal_effort_change = np.asarray([
        float(_attribute(sample, "effort_change") @ _attribute(sample, "effort_change"))
        for sample in _pre_event_nominal_samples(calibration)
        if not sample.reference_transition
    ])
    low_thresholds = sorted(set([
        *[float(np.quantile(nominal_scores, q)) for q in (0.95, 0.99, 0.999)],
        float(np.nextafter(nominal_scores.max(), np.inf)),
    ]))
    acceleration_thresholds = sorted(set(
        float(np.quantile(nominal_acceleration, q)) for q in (0.995, 0.999)
    ))
    effort_change_thresholds = (
        sorted(set([
            float(np.quantile(nominal_effort_change, 0.999)),
            float(np.nextafter(nominal_effort_change.max(), np.inf)),
        ]))
        if allow_persistent else [sys.float_info.max]
    )
    configs: list[DetectorConfig] = []
    transition_scales = (1.0, 4.0) if any(
        sample.reference_transition for sequence in sequences for sample in sequence
    ) else (1.0,)
    for transition_scale in transition_scales:
        for kappa in (0.5, 1.0, 1.5):
            for clip in (4.0, 6.0):
                cusum_thresholds = [
                    _nominal_cusum_threshold(
                        calibration, kappa, clip, transition_scale, quantile=q,
                    )
                    for q in (0.99, 0.999, 1.0)
                ]
                persistent_cusum_thresholds = [
                    _nominal_cusum_threshold(
                        calibration, kappa, clip, transition_scale,
                        "persistent_evidence", quantile=q,
                    )
                    for q in (0.99, 0.999, 1.0)
                ]
                for cusum in cusum_thresholds:
                    for mahalanobis_low in low_thresholds:
                        for mahalanobis_high in low_thresholds:
                            if mahalanobis_high < mahalanobis_low:
                                continue
                            for acceleration_threshold in acceleration_thresholds:
                                for persistent_cusum_enabled in (
                                    (True,) if allow_persistent else (False,)
                                ):
                                    persistent_thresholds = (
                                        persistent_cusum_thresholds
                                        if persistent_cusum_enabled
                                        else persistent_cusum_thresholds[-1:]
                                    )
                                    for persistent_cusum in persistent_thresholds:
                                        for effort_threshold in effort_change_thresholds:
                                            config = DetectorConfig(
                                                mahalanobis_low, mahalanobis_high,
                                                kappa, cusum, clip,
                                                acceleration_threshold, persistent_cusum,
                                                persistent_cusum_enabled, transition_scale,
                                                False, effort_threshold,
                                            )
                                            configs.append(config)
    candidates = _evaluate_candidates(sequences, configs, acceptance)
    feasible = [item for item in candidates if item[1]["pass"]]
    if feasible:
        config, metrics = min(feasible, key=lambda item: (
            item[1]["gust_latency_median_ms"],
            item[1]["gust_latency_p95_ms"],
            -item[1]["f1"],
        ))
        return config, {**metrics, "selection_status": "feasible"}
    config, metrics = min(candidates, key=lambda item: (
        _constraint_violation(item[1], acceptance),
        item[1]["missed_strong_events"],
        item[1]["missed_events"] + item[1]["false_alarm_events"],
    ))
    return config, {**metrics, "selection_status": "diagnostic_no_feasible_candidate"}


def _constraint_violation(
    metrics: dict[str, Any], acceptance: dict[str, float | int],
) -> float:
    upper = (
        ("false_alarms_per_hour", "max_false_alarms_per_hour"),
        ("gust_latency_median_ms", "max_gust_latency_median_ms"),
        ("missed_strong_events", "max_missed_strong_events"),
    )
    lower = (
        ("event_recall", "min_event_recall"),
        ("gust_recall", "min_gust_recall"),
        ("precision", "min_precision"),
        ("recall", "min_sample_recall"),
        ("f1", "min_f1"),
    )
    return sum(
        max(0.0, float(metrics[key]) - float(acceptance[limit]))
        / max(float(acceptance[limit]), 1.0)
        for key, limit in upper
    ) + sum(
        max(0.0, float(acceptance[limit]) - float(metrics[key]))
        / max(float(acceptance[limit]), 1e-12)
        for key, limit in lower
    )


def _evaluate(
    sequences: list[list[DetectorSample]], config: DetectorConfig,
    acceptance: dict[str, float | int] = DEFAULT_ACCEPTANCE,
) -> dict[str, Any]:
    return _evaluate_alarm_sequences([
        (sequence, _run_detector(sequence, config))
        for sequence in sequences
    ], acceptance)


def _evaluate_modes(
    sequences_by_mode: dict[FlightModeXY, list[list[DetectorSample]]],
    configs: dict[FlightModeXY, DetectorConfig],
    acceptance: dict[str, float | int] = DEFAULT_ACCEPTANCE,
) -> dict[str, Any]:
    return _evaluate_alarm_sequences([
        (sequence, _run_detector(sequence, configs[mode]))
        for mode, sequences in sequences_by_mode.items()
        for sequence in sequences
    ], acceptance)


def _evaluate_alarm_sequences(
    alarm_sequences: list[tuple[list[DetectorSample], list[bool]]],
    acceptance: dict[str, float | int] = DEFAULT_ACCEPTANCE,
) -> dict[str, Any]:
    false_alarms = 0
    transition_false_alarms = 0
    nominal_seconds = 0.0
    true_samples = false_positive_samples = false_negative_samples = 0
    event_delays: list[float] = []
    gust_delays: list[float] = []
    missed_events = missed_strong = total_events = strong_events = 0
    class_events: dict[str, list[int]] = defaultdict(lambda: [0, 0])
    false_alarm_examples: list[dict[str, Any]] = []
    missed_event_examples: list[dict[str, Any]] = []
    scenario_events: dict[
        tuple[str, str], list[tuple[DetectorSample, bool]]
    ] = defaultdict(list)

    for sequence, alarms in alarm_sequences:
        for index, (sample, alarm) in enumerate(zip(sequence, alarms)):
            scenario_events[
                (sample.source_vehicle, sample.scenario_id)
            ].append((sample, alarm))
            if index and not sequence[index - 1].wind_active and not sample.wind_active:
                nominal_seconds += sample.time_s - sequence[index - 1].time_s
            if alarm and sample.wind_active:
                true_samples += 1
            elif alarm:
                false_positive_samples += 1
            elif sample.wind_active:
                false_negative_samples += 1
            if alarm and not sample.wind_active and (index == 0 or not alarms[index - 1]):
                false_alarms += 1
                transition_false_alarms += int(sample.reference_transition)
                if len(false_alarm_examples) < 20:
                    false_alarm_examples.append({
                        "scenario_id": sample.scenario_id,
                        "source_vehicle": sample.source_vehicle,
                        "time_s": sample.time_s,
                        "reference_transition": sample.reference_transition,
                    })

    level_order = {"calm": 0, "weak": 1, "medium": 2, "strong": 3}
    # ponytail: collection currently has one disturbance per scenario.
    for (vehicle, scenario_id), values in scenario_events.items():
        active = sorted(
            ((sample, alarm) for sample, alarm in values if sample.wind_active),
            key=lambda item: item[0].time_s,
        )
        if not active:
            continue
        total_events += 1
        start = active[0][0]
        event_start_time_s = min(
            (
                sample.event_start_time_s
                for sample, _ in active
                if sample.event_start_time_s is not None
            ),
            default=start.time_s,
        )
        kind = start.disturbance_class
        level = max(
            (sample.wind_level for sample, _ in active),
            key=lambda value: level_order.get(value, -1),
        )
        strong = level == "strong"
        strong_events += int(strong)
        detected = next(
            (sample for sample, alarm in active if alarm), None,
        )
        class_events[kind][1] += 1
        if detected is None:
            missed_events += 1
            missed_strong += int(strong)
            if len(missed_event_examples) < 20:
                missed_event_examples.append({
                    "scenario_id": scenario_id,
                    "source_vehicle": vehicle,
                    "disturbance_class": kind,
                    "wind_level": level,
                    "start_time_s": event_start_time_s,
                })
            continue
        class_events[kind][0] += 1
        delay = max(0.0, detected.time_s - event_start_time_s)
        event_delays.append(delay)
        if "gust" in kind:
            gust_delays.append(delay)

    precision = true_samples / max(1, true_samples + false_positive_samples)
    recall = true_samples / max(1, true_samples + false_negative_samples)
    f1 = 2.0 * precision * recall / max(1e-12, precision + recall)
    event_recall = (total_events - missed_events) / max(1, total_events)
    class_recall = {
        kind: {"detected": values[0], "events": values[1], "recall": values[0] / values[1]}
        for kind, values in sorted(class_events.items())
    }
    gust_recall = min(
        (values["recall"] for kind, values in class_recall.items() if "gust" in kind),
        default=1.0,
    )
    false_alarms_per_hour = false_alarms * 3600.0 / max(nominal_seconds, 1e-12)
    result = {
        "pass": False,
        "events": total_events,
        "missed_events": missed_events,
        "event_recall": event_recall,
        "gust_recall": gust_recall,
        "missed_strong_events": missed_strong,
        "strong_events": strong_events,
        "strong_miss_rate": missed_strong / max(1, strong_events),
        "false_alarm_events": false_alarms,
        "false_alarm_transition_events": transition_false_alarms,
        "false_alarm_nontransition_events": false_alarms - transition_false_alarms,
        "false_alarms_per_hour": false_alarms_per_hour,
        "false_alarm_examples": false_alarm_examples,
        "missed_event_examples": missed_event_examples,
        "precision": precision,
        "recall": recall,
        "f1": f1,
        "latency_median_ms": _percentile_ms(event_delays, 50),
        "latency_p95_ms": _percentile_ms(event_delays, 95),
        "gust_latency_median_ms": _percentile_ms(gust_delays, 50),
        "gust_latency_p95_ms": _percentile_ms(gust_delays, 95),
        "by_disturbance_class": class_recall,
    }
    result["pass"] = bool(
        false_alarms_per_hour <= float(acceptance["max_false_alarms_per_hour"])
        and event_recall >= float(acceptance["min_event_recall"])
        and missed_strong <= int(acceptance["max_missed_strong_events"])
        and gust_recall >= float(acceptance["min_gust_recall"])
        and precision >= float(acceptance["min_precision"])
        and recall >= float(acceptance["min_sample_recall"])
        and f1 >= float(acceptance["min_f1"])
        and result["gust_latency_median_ms"]
        <= float(acceptance["max_gust_latency_median_ms"])
    )
    return result


def _run_detector(sequence: list[DetectorSample], config: DetectorConfig) -> list[bool]:
    positive = np.zeros(2)
    negative = np.zeros(2)
    persistent_cusum = 0.0
    low_history: list[bool] = []
    alarms: list[bool] = []
    wind_active = False
    clear_count = 0
    suspect_active = False
    suspect_quiet = 0
    for sample in sequence:
        z = sample.residual
        score = float(z @ z)
        transition_scale = config.transition_scale if sample.reference_transition else 1.0
        low_threshold = config.mahalanobis_low_threshold * transition_scale
        low_exceeded = score >= low_threshold
        low_history.append(low_exceeded)
        low_history = low_history[-3:]
        clipped = np.clip(z, -config.cusum_clip, config.cusum_clip)
        kappa = config.cusum_kappa * transition_scale
        positive = np.maximum(0.0, positive + clipped - kappa)
        negative = np.maximum(0.0, negative - clipped - kappa)
        persistent_cusum = max(
            0.0,
            PERSISTENT_CUSUM_DECAY * persistent_cusum
            + min(
                float(np.linalg.norm(sample.persistent_evidence)),
                config.cusum_clip,
            )
            - kappa,
        )
        acceleration_score = float(sample.acceleration @ sample.acceleration)
        effort_change = _attribute(sample, "effort_change")
        effort_change_score = float(effort_change @ effort_change)
        cusum_level = max(positive.max(), negative.max())
        acceleration_support = bool(
            acceleration_score >= config.acceleration_threshold * transition_scale
            and z @ sample.acceleration > 0.0
        )
        ambiguous_confirmed = bool(
            sum(low_history) >= 2
            and (
                acceleration_support
                or cusum_level >= 0.5 * config.cusum_threshold
            )
        )
        triggered = bool(
            score >= config.mahalanobis_high_threshold * transition_scale
            or (
                not sample.reference_transition
                and effort_change_score >= config.effort_change_threshold
            )
            or cusum_level >= config.cusum_threshold
            or (
                config.persistent_cusum_enabled
                and persistent_cusum >= config.persistent_cusum_threshold
            )
            or ambiguous_confirmed
        )
        clear_evidence = bool(
            score < 0.5 * low_threshold
            and cusum_level < 0.25 * config.cusum_threshold
            and (
                not config.persistent_cusum_enabled
                or persistent_cusum < 0.25 * config.persistent_cusum_threshold
            )
        )
        if triggered:
            wind_active = True
            clear_count = 0
            suspect_active = False
        elif wind_active:
            clear_count = clear_count + 1 if clear_evidence else 0
            if clear_count >= CLEAR_SAMPLES:
                wind_active = False
                positive.fill(0.0)
                negative.fill(0.0)
                persistent_cusum = 0.0
        elif config.suspect_enabled and low_exceeded:
            if not suspect_active:
                head_start = 0.2 * config.cusum_threshold
                positive = np.maximum(positive, head_start)
                negative = np.maximum(negative, head_start)
            suspect_active = True
            suspect_quiet = 0
        elif suspect_active:
            suspect_quiet += 1
            if suspect_quiet >= 2:
                suspect_active = False
        alarms.append(wind_active)
    return alarms


def _nominal_cusum_threshold(
    sequences: list[list[DetectorSample]], kappa: float, clip: float,
    transition_scale: float, attribute: str = "residual", *,
    quantile: float = 1.0,
) -> float:
    if not 0.0 <= quantile <= 1.0:
        raise ValueError("CUSUM calibration quantile must be in [0, 1]")
    levels: list[float] = []
    persistent = attribute == "persistent_evidence"
    decay = PERSISTENT_CUSUM_DECAY if persistent else 1.0
    for sequence in sequences:
        positive = 0.0 if persistent else np.zeros(2)
        negative = np.zeros(2)
        for sample in sequence:
            if sample.wind_active:
                break
            value = getattr(sample, attribute)
            z = (
                min(float(np.linalg.norm(value)), clip)
                if persistent else np.clip(value, -clip, clip)
            )
            effective_kappa = kappa * (
                transition_scale if sample.reference_transition else 1.0
            )
            positive = np.maximum(
                0.0, decay * positive + z - effective_kappa,
            )
            if persistent:
                levels.append(float(positive))
            else:
                negative = np.maximum(
                    0.0, negative - z - effective_kappa,
                )
                levels.append(max(float(positive.max()), float(negative.max())))
    return float(np.nextafter(np.quantile(levels, quantile), np.inf))


def _pre_event_nominal_samples(
    sequences: list[list[DetectorSample]],
) -> list[DetectorSample]:
    result: list[DetectorSample] = []
    for sequence in sequences:
        for sample in sequence:
            if sample.wind_active:
                break
            result.append(sample)
    return result


def _evidence_diagnostics(
    sequences: list[list[DetectorSample]],
) -> dict[str, Any]:
    samples = [sample for sequence in sequences for sample in sequence]
    return {
        attribute: _attribute_diagnostics(samples, attribute)
        for attribute in DIAGNOSTIC_ATTRIBUTES
    }


def _attribute_diagnostics(
    samples: list[DetectorSample],
    attribute: str,
    include_vehicles: bool = True,
) -> dict[str, Any]:
    nominal = _scores(samples, attribute, False)
    active = _scores(samples, attribute, True)
    result = {
        **_score_separation(nominal, active),
        "by_disturbance_class": {
            kind: _score_separation(
                nominal,
                _scores([
                    sample for sample in samples
                    if sample.disturbance_class == kind
                ], attribute, True),
            )
            for kind in sorted({
                sample.disturbance_class for sample in samples if sample.wind_active
            })
        },
    }
    if include_vehicles:
        result["by_vehicle"] = {
            vehicle: _attribute_diagnostics([
                sample for sample in samples if sample.source_vehicle == vehicle
            ], attribute, False)
            for vehicle in sorted({sample.source_vehicle for sample in samples})
        }
    return result


def _scores(
    samples: list[DetectorSample], attribute: str, wind_active: bool,
) -> np.ndarray:
    return np.asarray([
        float(value @ value)
        for sample in samples if sample.wind_active is wind_active
        for value in [_attribute(sample, attribute)]
    ])


def _score_separation(nominal: np.ndarray, active: np.ndarray) -> dict[str, Any]:
    return {
        "nominal_samples": int(nominal.size),
        "wind_samples": int(active.size),
        "auc": _auc(nominal, active),
        "nominal_score_quantiles": _score_quantiles(nominal),
        "wind_score_quantiles": _score_quantiles(active),
    }


def _score_quantiles(values: np.ndarray) -> dict[str, float] | None:
    if not values.size:
        return None
    return {
        f"p{int(percentile * 100)}": float(np.quantile(values, percentile))
        for percentile in (0.5, 0.95, 0.99)
    }


def _auc(nominal: np.ndarray, active: np.ndarray) -> float | None:
    if not nominal.size or not active.size:
        return None
    ordered = np.sort(nominal)
    lower = np.searchsorted(ordered, active, side="left")
    upper = np.searchsorted(ordered, active, side="right")
    return float(np.sum(lower + 0.5 * (upper - lower)) / (nominal.size * active.size))


def _percentile_ms(values: list[float], percentile: float) -> float:
    return float(np.percentile(values, percentile) * 1000.0) if values else float("inf")


def main() -> None:
    parser = argparse.ArgumentParser(description="Tune and test the two-mode baseline AURA detector.")
    parser.add_argument("--dataset-root", required=True)
    parser.add_argument("--artifacts-dir", required=True)
    parser.add_argument("--report", required=True)
    parser.add_argument("--model-config", default=str(package_share() / "config/model.yaml"))
    parser.add_argument("--mode", choices=[mode.value for mode in FlightModeXY])
    parser.add_argument("--fast-ablation", action="store_true")
    parser.add_argument("--hover-replay", action="store_true")
    parser.add_argument("--moving-replay", action="store_true")
    args = parser.parse_args()
    if args.hover_replay and args.moving_replay:
        parser.error("choose one replay mode")
    if args.hover_replay and args.mode != FlightModeXY.HOVER.value:
        parser.error("--hover-replay requires --mode HOVER")
    if args.moving_replay and args.mode != FlightModeXY.MOVING.value:
        parser.error("--moving-replay requires --mode MOVING")
    try:
        report = tune_detector(
            Path(args.dataset_root).expanduser().resolve(),
            Path(args.artifacts_dir).expanduser().resolve(),
            Path(args.model_config).expanduser().resolve(),
            FlightModeXY(args.mode) if args.mode else None,
            args.fast_ablation,
            args.hover_replay or args.moving_replay,
        )
        write_json(Path(args.report).expanduser().resolve(), report)
    except Exception as exc:
        print(f"AURA_DETECTOR_TUNE_FAILED: {exc}", file=sys.stderr)
        raise SystemExit(2)
    print(json.dumps(report, indent=2))
    print(f"{report['status']}: {args.report}", file=sys.stderr)


def main_hover_shadow() -> None:
    parser = argparse.ArgumentParser(
        description="Validate the frozen HOVER detector on a new raw Gazebo campaign.",
    )
    parser.add_argument("--campaign-root", required=True)
    parser.add_argument("--reference-dataset-root", required=True)
    parser.add_argument("--artifacts-dir", required=True)
    parser.add_argument("--frozen-report", required=True)
    parser.add_argument("--report", required=True)
    parser.add_argument("--model-config", default=str(package_share() / "config/model.yaml"))
    parser.add_argument(
        "--collection-config",
        default=str(package_share() / "config/aura_collection.yaml"),
    )
    parser.add_argument(
        "--signal-map", default=str(package_share() / "config/signal_map.yaml"),
    )
    parser.add_argument("--scenario-dir", default=str(package_share() / "scenarios"))
    args = parser.parse_args()
    try:
        report = validate_hover_shadow(
            Path(args.campaign_root).expanduser().resolve(),
            Path(args.reference_dataset_root).expanduser().resolve(),
            Path(args.artifacts_dir).expanduser().resolve(),
            Path(args.frozen_report).expanduser().resolve(),
            Path(args.model_config).expanduser().resolve(),
            Path(args.collection_config).expanduser().resolve(),
            Path(args.signal_map).expanduser().resolve(),
            Path(args.scenario_dir).expanduser().resolve(),
        )
        write_json(Path(args.report).expanduser().resolve(), report)
    except Exception as exc:
        print(f"AURA_HOVER_GAZEBO_SHADOW_FAILED: {exc}", file=sys.stderr)
        raise SystemExit(2)
    print(json.dumps(report, indent=2))
    print(f"{report['status']}: {args.report}", file=sys.stderr)


def main_moving_shadow() -> None:
    parser = argparse.ArgumentParser(
        description="Validate the frozen MOVING detector on a new raw Gazebo campaign.",
    )
    parser.add_argument("--campaign-root", required=True)
    parser.add_argument("--frozen-report", required=True)
    parser.add_argument("--report", required=True)
    parser.add_argument("--model-config", default=str(package_share() / "config/model.yaml"))
    parser.add_argument(
        "--collection-config",
        default=str(package_share() / "config/aura_collection.yaml"),
    )
    parser.add_argument(
        "--signal-map", default=str(package_share() / "config/signal_map.yaml"),
    )
    parser.add_argument("--scenario-dir", default=str(package_share() / "scenarios"))
    args = parser.parse_args()
    try:
        report = validate_moving_shadow(
            Path(args.campaign_root).expanduser().resolve(),
            Path(args.frozen_report).expanduser().resolve(),
            Path(args.model_config).expanduser().resolve(),
            Path(args.collection_config).expanduser().resolve(),
            Path(args.signal_map).expanduser().resolve(),
            Path(args.scenario_dir).expanduser().resolve(),
        )
        write_json(Path(args.report).expanduser().resolve(), report)
    except Exception as exc:
        print(f"AURA_MOVING_GAZEBO_SHADOW_FAILED: {exc}", file=sys.stderr)
        raise SystemExit(2)
    print(json.dumps(report, indent=2))
    print(f"{report['status']}: {args.report}", file=sys.stderr)
    if not report["pass"]:
        raise SystemExit(2)
