from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np

from aura_data_acquisition.common import package_share, write_json

from .feature_contract import load_feature_contract
from .interfaces import FlightModeXY
from .mode_manager import load_mode_manager_config
from .train_varx import _load_sequences
from .varx import VarxConfig, VarxModel, free_run_rmse, one_step_residuals


def evaluate_varx(
    dataset_root: Path,
    artifacts_dir: Path,
    feature_map_path: Path,
    model_config_path: Path,
    split: str,
) -> dict[str, Any]:
    contract = load_feature_contract(feature_map_path)
    selection = contract.get(f"{split}_selection")
    if not isinstance(selection, dict):
        raise ValueError(f"missing {split}_selection in feature map")
    training = json.loads((artifacts_dir / "reports" / "varx_training_report.json").read_text(encoding="utf-8"))
    models = _load_models(artifacts_dir, training)
    max_lag = max(max(model.config.na, model.config.nb) for model in models.values())
    sequences = _load_sequences(
        dataset_root / split / "aura_control.csv.gz", contract, selection,
        load_mode_manager_config(model_config_path), max_lag,
    )
    report: dict[str, Any] = {"status": "AURA_VARX_EVALUATED", "split": split, "modes": {}}
    for mode in FlightModeXY:
        residuals = one_step_residuals(models[mode], sequences[mode])
        errors = np.vstack(residuals)
        report["modes"][mode.value] = {
            "sequences": len(residuals),
            "rows": int(len(errors)),
            "rmse_axis_m_s": np.sqrt(np.mean(errors * errors, axis=0)).tolist(),
            "rmse_vector_m_s": float(np.sqrt(np.mean(np.sum(errors * errors, axis=1)))),
            "bias_axis_m_s": errors.mean(axis=0).tolist(),
            "free_run_rmse_m_s": free_run_rmse(models[mode], sequences[mode]),
            "acf_lags_1_to_20": _acf(residuals, 20).tolist(),
            "ljung_box_q_lag_20": _ljung_box(residuals, 20).tolist(),
        }
    return report


def _load_models(artifacts_dir: Path, training: dict[str, Any]) -> dict[FlightModeXY, VarxModel]:
    result: dict[FlightModeXY, VarxModel] = {}
    for mode in FlightModeXY:
        selected = training["modes"][mode.value]["selected"]
        config = VarxConfig(
            int(selected["na"]), int(selected["nb"]), float(selected["ridge"]),
            include_inputs=mode is FlightModeXY.MOVING,
        )
        with np.load(artifacts_dir / "varx" / f"{mode.value.lower()}.npz") as artifact:
            u_mean = artifact["u_mean"]
            u_scale = artifact["u_scale"]
            result[mode] = VarxModel(
                config, artifact["coefficients"], artifact["y_mean"], artifact["y_scale"],
                u_mean if len(u_mean) else None, u_scale if len(u_scale) else None,
                int(selected["design_rank"]), float(selected["design_condition"]),
            )
    return result


def _acf(residuals: list[np.ndarray], max_lag: int) -> np.ndarray:
    values = np.zeros((max_lag, 2))
    denominator = np.zeros(2)
    numerator = np.zeros((max_lag, 2))
    for error in residuals:
        centered = error - error.mean(axis=0)
        denominator += np.sum(centered * centered, axis=0)
        for lag in range(1, min(max_lag + 1, len(centered))):
            numerator[lag - 1] += np.sum(centered[:-lag] * centered[lag:], axis=0)
    valid = denominator > 0
    values[:, valid] = numerator[:, valid] / denominator[valid]
    return values


def _ljung_box(residuals: list[np.ndarray], max_lag: int) -> np.ndarray:
    rows = sum(len(error) for error in residuals)
    acf = _acf(residuals, max_lag)
    lags = np.arange(1, max_lag + 1)
    return rows * (rows + 2) * np.sum(acf * acf / (rows - lags)[:, None], axis=0)


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate frozen AURA VARX artifacts without retraining.")
    parser.add_argument("--dataset-root", required=True)
    parser.add_argument("--artifacts-dir", required=True)
    parser.add_argument("--split", choices=["validation", "test"], default="test")
    parser.add_argument("--report", required=True)
    parser.add_argument("--feature-map", default=str(package_share() / "config/feature_map.yaml"))
    parser.add_argument("--model-config", default=str(package_share() / "config/model.yaml"))
    args = parser.parse_args()
    try:
        report = evaluate_varx(
            Path(args.dataset_root).expanduser().resolve(),
            Path(args.artifacts_dir).expanduser().resolve(),
            Path(args.feature_map).expanduser().resolve(),
            Path(args.model_config).expanduser().resolve(), args.split,
        )
        write_json(Path(args.report).expanduser().resolve(), report)
    except Exception as exc:
        print(f"AURA_VARX_EVALUATION_FAILED: {exc}", file=sys.stderr)
        raise SystemExit(2)
    print(json.dumps(report, indent=2))
    print(f"AURA_VARX_EVALUATION_PASS: {args.report}", file=sys.stderr)
