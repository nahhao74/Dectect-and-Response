import csv
import gzip
from pathlib import Path

import numpy as np
import yaml

from aura.train_varx import _choose_candidate, train_varx
from aura.evaluate_varx import evaluate_varx


FIELDS = [
    "source_vehicle", "flight_id", "scenario_id", "record_time_s", "aura_stage",
    "aura_usable", "aura_wind_active_label", "phase", "vx_ref_body_flu_m_s",
    "vy_ref_body_flu_m_s", "vx_meas_body_flu_m_s", "vy_meas_body_flu_m_s",
]


def _write_split(root: Path, split: str, stage: str) -> None:
    path = root / split / "aura_control.csv.gz"
    path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(path, "wt", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        for mode in ("hover", "moving"):
            y = np.array([0.1, -0.1])
            for index in range(80):
                u = np.zeros(2) if mode == "hover" else np.array([
                    np.sin(index / 5.0), np.cos(index / 7.0),
                ])
                y = (
                    y @ np.array([[0.4, 0.05], [-0.02, 0.35]])
                    + u @ np.array([[0.2, 0.0], [0.0, 0.2]])
                    + np.array([0.01 * np.sin(index / 5.0), 0.01 * np.cos(index / 7.0)])
                )
                writer.writerow({
                    "source_vehicle": "A", "flight_id": f"{split}-{mode}",
                    "scenario_id": f"{split}-{mode}", "record_time_s": index / 100.0,
                    "aura_stage": "01_hover_nominal" if mode == "hover" else stage,
                    "aura_usable": "1", "aura_wind_active_label": "0",
                    "phase": "settle", "vx_ref_body_flu_m_s": u[0],
                    "vy_ref_body_flu_m_s": u[1], "vx_meas_body_flu_m_s": y[0],
                    "vy_meas_body_flu_m_s": y[1],
                })


def test_train_varx_publishes_only_selected_artifacts(tmp_path: Path):
    root = tmp_path / "dataset"
    _write_split(root, "train", "02_moving_nominal")
    _write_split(root, "validation", "05_validation")
    _write_split(root, "test", "06_holdout")
    (root / "manifests").mkdir()
    (root / "manifests" / "dataset_manifest.json").write_text("{}", encoding="utf-8")
    config_dir = Path(__file__).resolve().parents[1] / "config"
    model_config = tmp_path / "model.yaml"
    model_config.write_text(yaml.safe_dump({
        "mode_manager": {"hover_max_speed_m_s": 0.2, "moving_min_speed_m_s": 0.3,
                         "enter_samples": 2, "exit_samples": 3, "startup_mode": "HOVER"},
        "varx": {"na_candidates": [1], "nb_candidates": [0, 1], "ridge_candidates": [1e-4],
                 "max_design_condition": 1e8, "max_spectral_radius": 0.999,
                 "selection_tolerance_fraction": 0.02},
    }), encoding="utf-8")

    report = train_varx(root, tmp_path / "artifacts" / "current", config_dir / "feature_map.yaml", model_config)

    assert report["status"] == "AURA_VARX_PASS"
    assert (tmp_path / "artifacts" / "current" / "varx" / "hover.npz").is_file()
    assert (tmp_path / "artifacts" / "current" / "varx" / "moving.npz").is_file()

    evaluation = evaluate_varx(root, tmp_path / "artifacts" / "current", config_dir / "feature_map.yaml", model_config, "test")

    assert evaluation["status"] == "AURA_VARX_EVALUATED"
    assert evaluation["modes"]["HOVER"]["rows"] > 0
    assert evaluation["modes"]["MOVING"]["rows"] > 0


def test_selector_uses_residual_whiteness_before_complexity():
    _, selected = _choose_candidate([
        (None, {"na": 4, "nb": 0, "ridge": 0.0, "one_step_rmse_m_s": 0.0100,
                "free_run_rmse_m_s": 0.020, "residual_acf_rms": 0.05, "spectral_radius": 0.90}),
        (None, {"na": 3, "nb": 0, "ridge": 0.0, "one_step_rmse_m_s": 0.0101,
                "free_run_rmse_m_s": 0.021, "residual_acf_rms": 0.20, "spectral_radius": 0.91}),
        (None, {"na": 3, "nb": 0, "ridge": 0.1, "one_step_rmse_m_s": 0.0101,
                "free_run_rmse_m_s": 0.030, "residual_acf_rms": 0.20, "spectral_radius": 0.92}),
    ], 0.02)

    assert selected["na"] == 4
    assert selected["ridge"] == 0.0
