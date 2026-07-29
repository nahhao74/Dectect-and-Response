from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path
from typing import Any

from .hgdo_replay import evaluate_observer, load_sequences
from .input_audit import write_json_atomic
from .uio import LipschitzUnknownInputObserver, UioConfig


UIO_BANDWIDTH_CANDIDATES = (
    5.0, 8.0, 10.0, 15.0, 20.0, 30.0, 40.0, 60.0, 70.0, 80.0, 90.0,
)


def tune(dataset_root: Path) -> dict[str, Any]:
    validation = load_sequences(dataset_root / "validation" / "aura_control.csv.gz")
    holdout = load_sequences(dataset_root / "test" / "aura_control.csv.gz")
    candidates = []
    for bandwidth in UIO_BANDWIDTH_CANDIDATES:
        config = UioConfig(bandwidth_rad_s=bandwidth)
        metrics = evaluate_observer(
            validation,
            lambda config=config: LipschitzUnknownInputObserver(config),
        )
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
    config = UioConfig(**selected["config"])
    selected["development_holdout"] = evaluate_observer(
        holdout,
        lambda: LipschitzUnknownInputObserver(config),
    )
    return {
        "status": "WISE_UIO_BASELINE_PASS" if feasible else "WISE_UIO_BASELINE_FAIL",
        "pass": bool(feasible),
        "selection_status": "feasible" if feasible else "diagnostic_no_feasible_candidate",
        "acceptance": {
            "minimum_event_recall": 0.80,
            "maximum_saturation_fraction": 0.01,
        },
        "design": {
            "state": ["vx", "vy", "dx", "dy"],
            "output": ["vx", "vy"],
            "lipschitz_gamma": 0.0,
            "unknown_input_rank_condition": "rank(C E) = rank(E) = 2",
            "augmented_observability_rank": 4,
            "lmi_feasibility_basis": (
                "gamma=0 and repeated discrete pole strictly inside unit circle"
            ),
            "runtime_lmi_solver": False,
        },
        "selection_scope": "validation only; test is development holdout",
        "physical_model_modified": False,
        "candidate_count": len(candidates),
        "selected": selected,
        "candidates": candidates,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Tune WISE Lipschitz UIO for HOVER.")
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = tune(args.dataset_root)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")


if __name__ == "__main__":
    main()
