from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import shutil
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

from aura_data_acquisition.common import (
    atomic_replace_directory,
    load_yaml,
    package_share,
    sha256_file,
    write_json,
)

from .feature_contract import load_feature_contract
from .interfaces import AuraInput, FlightModeXY
from .mode_manager import ModeManager, load_mode_manager_config
from .varx import (
    VarxConfig, VarxModel, fit_varx, free_run_rmse, one_step_rmse,
    residual_acf_rms,
)


def train_varx(
    dataset_root: Path,
    artifacts_dir: Path,
    feature_map_path: Path,
    model_config_path: Path,
) -> dict[str, Any]:
    feature_map = load_feature_contract(feature_map_path)
    model_config = load_yaml(model_config_path)
    varx_config = _varx_config(model_config)
    max_lag = max(max(varx_config["na"]), max(varx_config["nb"]))
    mode_config = load_mode_manager_config(model_config_path)
    train = _load_sequences(dataset_root / "train" / "aura_control.csv.gz", feature_map,
                            feature_map["training_selection"], mode_config, max_lag)
    validation = _load_sequences(dataset_root / "validation" / "aura_control.csv.gz", feature_map,
                                 feature_map["validation_selection"], mode_config, max_lag)
    selected: dict[FlightModeXY, VarxModel] = {}
    report: dict[str, Any] = {"status": "AURA_VARX_PASS", "modes": {}}
    for mode in FlightModeXY:
        model, mode_report = _select_model(
            train[mode], validation[mode], mode, varx_config,
        )
        selected[mode] = model
        report["modes"][mode.value] = mode_report
    _publish_artifacts(artifacts_dir, selected, report, dataset_root, feature_map_path, model_config_path)
    report["artifacts_dir"] = str(artifacts_dir)
    return report


def _varx_config(document: dict[str, Any]) -> dict[str, Any]:
    values = document.get("varx", {})
    try:
        result = {
            "na": [int(value) for value in values["na_candidates"]],
            "nb": [int(value) for value in values["nb_candidates"]],
            "ridge": [float(value) for value in values["ridge_candidates"]],
            "max_condition": float(values["max_design_condition"]),
            "max_radius": float(values["max_spectral_radius"]),
            "tolerance": float(values["selection_tolerance_fraction"]),
        }
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("invalid varx configuration") from exc
    if not result["na"] or not result["nb"] or not result["ridge"] or result["tolerance"] < 0:
        raise ValueError("VARX candidates must not be empty")
    return result


def _load_sequences(
    path: Path,
    contract: dict[str, Any],
    selection: dict[str, Any],
    mode_config: Any,
    max_lag: int,
) -> dict[FlightModeXY, list[tuple[np.ndarray, np.ndarray]]]:
    if not path.is_file():
        raise ValueError(f"missing control dataset: {path}")
    required = dict(selection.get("required_columns", {}))
    allowed = {column: set(values) for column, values in selection.get("allowed_values", {}).items()}
    stages = set(selection.get("allowed_stages", []))
    group_columns = list(contract["sequence"]["group_columns"])
    order_column = str(contract["sequence"]["order_column"])
    y_columns = [item["dataset_column"] for item in contract["target"]["signals"]]
    u_columns = [item["dataset_column"] for item in contract["exogenous_inputs"]["signals"]]
    groups: dict[tuple[str, ...], list[tuple[float, dict[str, str] | None]]] = defaultdict(list)
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        columns = set(reader.fieldnames or [])
        needed = set(group_columns + [order_column, "aura_stage", *required, *allowed, *y_columns, *u_columns])
        missing = sorted(needed - columns)
        if missing:
            raise ValueError(f"missing VARX columns in {path}: {missing}")
        for row in reader:
            key = tuple(row[column] for column in group_columns)
            try:
                order = float(row[order_column])
            except (TypeError, ValueError):
                order = float("inf")
            if stages and row.get("aura_stage") not in stages:
                groups[key].append((order, None))
                continue
            if any(row.get(column) != value for column, value in required.items()):
                groups[key].append((order, None))
                continue
            if any(row.get(column) not in values for column, values in allowed.items()):
                groups[key].append((order, None))
                continue
            groups[key].append((order, row))
    sequences = {FlightModeXY.HOVER: [], FlightModeXY.MOVING: []}
    for entries in groups.values():
        entries.sort(key=lambda item: item[0])
        rows = [row for _, row in entries]
        _append_segments(
            rows, sequences, y_columns, u_columns, order_column, contract,
            mode_config, max_lag, float(selection.get("warmup_after_gap_s", 0.0)),
        )
    if not all(sequences.values()):
        missing = [mode.value for mode, values in sequences.items() if not values]
        raise ValueError(f"no valid VARX sequences for modes: {missing}")
    return sequences


def _append_segments(
    rows: list[dict[str, str] | None],
    output: dict[FlightModeXY, list[tuple[np.ndarray, np.ndarray]]],
    y_columns: list[str],
    u_columns: list[str],
    order_column: str,
    contract: dict[str, Any],
    mode_config: Any,
    max_lag: int,
    warmup_after_gap_s: float,
) -> None:
    manager = ModeManager(mode_config)
    active_mode: FlightModeXY | None = None
    ys: list[list[float]] = []
    us: list[list[float]] = []
    previous_time: float | None = None
    discard_until: float | None = None
    needs_warmup = False
    max_gap = float(contract["sequence"]["max_gap_s"])

    def flush() -> None:
        nonlocal ys, us
        if active_mode is not None and len(ys) > max_lag:
            output[active_mode].append((np.asarray(ys), np.asarray(us)))
        ys, us = [], []

    for row in rows:
        if row is None:
            flush()
            previous_time = None
            discard_until = None
            needs_warmup = True
            continue
        try:
            timestamp = float(row[order_column])
            y = [float(row[column]) for column in y_columns]
            u = [float(row[column]) for column in u_columns]
        except (TypeError, ValueError):
            flush()
            previous_time = None
            discard_until = None
            needs_warmup = True
            continue
        if not np.isfinite([timestamp, *y, *u]).all() or (
            previous_time is not None and timestamp - previous_time > max_gap
        ):
            flush()
            previous_time = None
            discard_until = None
            needs_warmup = True
            continue
        if needs_warmup and discard_until is None:
            discard_until = timestamp + warmup_after_gap_s
        if discard_until is not None:
            if timestamp < discard_until:
                continue
            discard_until = None
            needs_warmup = False
        mode = manager.update(AuraInput(
            timestamp_us=int(timestamp * 1e6), sample_is_new=True, command_valid=True,
            vx_ref_body_flu_m_s=u[0], vy_ref_body_flu_m_s=u[1],
            vx_meas_body_flu_m_s=y[0], vy_meas_body_flu_m_s=y[1],
            roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.0, thrust=0.0,
        ))
        if active_mode is not None and mode is not active_mode:
            flush()
        active_mode = mode
        ys.append(y)
        us.append(u)
        previous_time = timestamp
    flush()


def _select_model(
    train: list[tuple[np.ndarray, np.ndarray]],
    validation: list[tuple[np.ndarray, np.ndarray]],
    mode: FlightModeXY,
    tuning: dict[str, Any],
) -> tuple[VarxModel, dict[str, Any]]:
    candidates: list[tuple[VarxModel, dict[str, Any]]] = []
    report: list[dict[str, Any]] = []
    for na in tuning["na"]:
        for nb in ([0] if mode is FlightModeXY.HOVER else tuning["nb"]):
            for ridge in tuning["ridge"]:
                config = VarxConfig(na, nb, ridge, include_inputs=mode is FlightModeXY.MOVING)
                record: dict[str, Any] = {"na": na, "nb": nb, "ridge": ridge}
                try:
                    model = fit_varx(train, config)
                    record.update({
                        "design_rank": model.design_rank,
                        "design_condition": model.design_condition,
                        "spectral_radius": model.spectral_radius(),
                        "one_step_rmse_m_s": one_step_rmse(model, validation),
                        "free_run_rmse_m_s": free_run_rmse(model, validation),
                        "residual_acf_rms": residual_acf_rms(model, validation),
                    })
                    passed = (
                        np.isfinite(record["one_step_rmse_m_s"])
                        and record["design_condition"] <= tuning["max_condition"]
                        and record["spectral_radius"] <= tuning["max_radius"]
                    )
                    record["pass"] = bool(passed)
                    if passed:
                        candidates.append((model, record))
                except (ValueError, np.linalg.LinAlgError) as exc:
                    record.update({"pass": False, "error": str(exc)})
                report.append(record)
    if not candidates:
        raise ValueError(f"no acceptable {mode.value} VARX candidate")
    model, selected = _choose_candidate(candidates, tuning["tolerance"])
    return model, {"selected": selected, "candidates": report, "train_sequences": len(train), "validation_sequences": len(validation)}


def _choose_candidate(
    candidates: list[tuple[VarxModel, dict[str, Any]]], tolerance: float,
) -> tuple[VarxModel, dict[str, Any]]:
    best_rmse = min(record["one_step_rmse_m_s"] for _, record in candidates)
    near_best = [item for item in candidates if item[1]["one_step_rmse_m_s"] <= best_rmse * (1.0 + tolerance)]
    return min(near_best, key=lambda item: (
        item[1]["residual_acf_rms"],
        item[1]["free_run_rmse_m_s"],
        item[1]["na"] + item[1]["nb"],
        item[1]["one_step_rmse_m_s"],
        item[1]["spectral_radius"],
        -item[1]["ridge"],
    ))


def _publish_artifacts(
    artifacts_dir: Path,
    models: dict[FlightModeXY, VarxModel],
    report: dict[str, Any],
    dataset_root: Path,
    feature_map_path: Path,
    model_config_path: Path,
) -> None:
    candidate = artifacts_dir.with_name(artifacts_dir.name + ".candidate")
    if candidate.exists():
        shutil.rmtree(candidate)
    try:
        varx_dir = candidate / "varx"
        metadata_dir = candidate / "metadata"
        reports_dir = candidate / "reports"
        varx_dir.mkdir(parents=True)
        metadata_dir.mkdir()
        reports_dir.mkdir()
        for mode, model in models.items():
            np.savez(varx_dir / f"{mode.value.lower()}.npz", coefficients=model.coefficients,
                     y_mean=model.y_mean, y_scale=model.y_scale,
                     u_mean=model.u_mean if model.u_mean is not None else np.empty(0),
                     u_scale=model.u_scale if model.u_scale is not None else np.empty(0))
        manifest = dataset_root / "manifests" / "dataset_manifest.json"
        if not manifest.is_file():
            raise ValueError(f"missing dataset manifest: {manifest}")
        metadata_dir.joinpath("dataset_manifest_hash.txt").write_text(sha256_file(manifest) + "\n", encoding="utf-8")
        config_hash = hashlib.sha256((sha256_file(feature_map_path) + sha256_file(model_config_path)).encode()).hexdigest()
        metadata_dir.joinpath("training_config_hash.txt").write_text(config_hash + "\n", encoding="utf-8")
        write_json(reports_dir / "varx_training_report.json", report)
        atomic_replace_directory(candidate, artifacts_dir)
    except Exception:
        if candidate.exists():
            shutil.rmtree(candidate)
        raise


def main() -> None:
    parser = argparse.ArgumentParser(description="Fit and publish AURA nominal VARX artifacts.")
    parser.add_argument("--dataset-root", required=True)
    parser.add_argument("--artifacts-dir", required=True)
    parser.add_argument("--feature-map", default=str(package_share() / "config/feature_map.yaml"))
    parser.add_argument("--model-config", default=str(package_share() / "config/model.yaml"))
    args = parser.parse_args()
    try:
        report = train_varx(
            Path(args.dataset_root).expanduser().resolve(),
            Path(args.artifacts_dir).expanduser().resolve(),
            Path(args.feature_map).expanduser().resolve(),
            Path(args.model_config).expanduser().resolve(),
        )
    except Exception as exc:
        print(f"AURA_VARX_FAILED: {exc}", file=sys.stderr)
        raise SystemExit(2)
    print(json.dumps(report, indent=2))
    print(f"AURA_VARX_PASS: {report['artifacts_dir']}", file=sys.stderr)
