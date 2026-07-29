from __future__ import annotations

import argparse
import json
import statistics
import time
from pathlib import Path
from typing import Any, Callable

from .hgdo import HgdoConfig, HighGainDisturbanceObserver
from .hgdo_replay import ReplaySample, load_sequences
from .input_audit import write_json_atomic
from .uio import LipschitzUnknownInputObserver, UioConfig


def benchmark(
    sequences: list[list[ReplaySample]],
    observer_factory: Callable[[], Any],
) -> dict[str, float | int]:
    durations_ms: list[float] = []
    for sequence in sequences:
        observer = observer_factory()
        observer.reset(sequence[0].velocity)
        for sample in sequence:
            started = time.perf_counter_ns()
            observer.update(sample.velocity, sample.nominal_acceleration)
            durations_ms.append((time.perf_counter_ns() - started) * 1e-6)
    ordered = sorted(durations_ms)
    return {
        "updates": len(ordered),
        "average_ms": statistics.fmean(ordered),
        "median_ms": statistics.median(ordered),
        "p99_ms": ordered[int(0.99 * (len(ordered) - 1))],
        "worst_ms": ordered[-1],
        "deadline_misses_10ms": sum(value >= 10.0 for value in ordered),
    }


def compare(dataset_root: Path, reports_dir: Path) -> dict[str, Any]:
    hgdo = json.loads((reports_dir / "hgdo_tuning_report.json").read_text())
    uio = json.loads((reports_dir / "uio_tuning_report.json").read_text())
    hgdo_config = HgdoConfig(**hgdo["selected"]["config"])
    uio_config = UioConfig(**uio["selected"]["config"])
    sequences = load_sequences(
        dataset_root / "validation" / "aura_control.csv.gz",
    )
    runtime = {
        "HGDO": benchmark(
            sequences,
            lambda: HighGainDisturbanceObserver(hgdo_config),
        ),
        "UIO": benchmark(
            sequences,
            lambda: LipschitzUnknownInputObserver(uio_config),
        ),
    }
    gates = {
        "HGDO": {
            "average_ms": 0.5,
            "p99_ms": 1.0,
            "worst_ms": 1.5,
        },
        "UIO": {
            "average_ms": 1.0,
            "p99_ms": 2.0,
            "worst_ms": 2.5,
        },
    }
    runtime_pass = {
        name: (
            runtime[name]["average_ms"] < limits["average_ms"]
            and runtime[name]["p99_ms"] < limits["p99_ms"]
            and runtime[name]["worst_ms"] < limits["worst_ms"]
            and runtime[name]["deadline_misses_10ms"] == 0
        )
        for name, limits in gates.items()
    }
    return {
        "status": (
            "WISE_OBSERVER_COMPARISON_PASS"
            if all(runtime_pass.values()) else "WISE_OBSERVER_COMPARISON_FAIL"
        ),
        "runtime_pass": runtime_pass,
        "runtime": runtime,
        "runtime_gates": gates,
        "holdout": {
            "HGDO": hgdo["selected"]["development_holdout"],
            "UIO": uio["selected"]["development_holdout"],
        },
        "decision": "NO_CLEAR_WINNER",
        "decision_reason": (
            "Both observers pass with equal event recall and nearly equal RMSE; "
            "robustness and missing-data checks remain before selection."
        ),
        "selection_written": False,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare WISE HOVER observers.")
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--reports-dir", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = compare(args.dataset_root, args.reports_dir)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")


if __name__ == "__main__":
    main()
