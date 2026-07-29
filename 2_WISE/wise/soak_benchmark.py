from __future__ import annotations

import argparse
import gc
import json
import statistics
import time
import tracemalloc
from array import array
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from .hgdo import HgdoConfig, HighGainDisturbanceObserver
from .hgdo_replay import load_sequences
from .input_audit import write_json_atomic
from .uio import LipschitzUnknownInputObserver, UioConfig


UPDATE_HZ = 100.0
CERTIFICATION_DURATION_S = 1800.0


def _summarize(values: Sequence[float]) -> dict[str, float | int]:
    ordered = sorted(values)
    return {
        "average_ms": statistics.fmean(ordered),
        "median_ms": statistics.median(ordered),
        "p95_ms": ordered[int(0.95 * (len(ordered) - 1))],
        "p99_ms": ordered[int(0.99 * (len(ordered) - 1))],
        "worst_ms": ordered[-1],
        "deadline_misses_10ms": sum(value >= 10.0 for value in ordered),
    }


def run_soak(
    dataset_root: Path,
    reports_dir: Path,
    duration_s: float,
    *,
    realtime_paced: bool = True,
    scheduler_evidence: dict[str, Any] | None = None,
) -> dict[str, Any]:
    if duration_s <= 0.0:
        raise ValueError("duration_s must be positive")
    sequences = load_sequences(dataset_root / "test" / "aura_control.csv.gz")
    if not sequences:
        raise ValueError("No HOVER holdout sequences")
    hgdo_report = json.loads(
        (reports_dir / "hgdo_tuning_report.json").read_text(),
    )
    uio_report = json.loads(
        (reports_dir / "uio_tuning_report.json").read_text(),
    )
    observers = {
        "HGDO": HighGainDisturbanceObserver(
            HgdoConfig(**hgdo_report["selected"]["config"]),
        ),
        "UIO": LipschitzUnknownInputObserver(
            UioConfig(**uio_report["selected"]["config"]),
        ),
    }
    updates = max(1, round(duration_s * UPDATE_HZ))
    wall_durations = {
        name: array("d", [0.0]) * updates for name in observers
    }
    cpu_durations = {
        name: array("d", [0.0]) * updates for name in observers
    }
    wakeup_jitter_ms = array("d", [0.0]) * updates

    warmup = sequences[0][: min(100, len(sequences[0]))]
    for observer in observers.values():
        observer.reset(warmup[0].velocity)
        for sample in warmup:
            observer.update(sample.velocity, sample.nominal_acceleration)

    gc.collect()
    tracemalloc.start()
    memory_before = tracemalloc.get_traced_memory()[0]
    wall_start = time.monotonic()
    cpu_start = time.process_time()
    deadline = wall_start
    sequence_index = sample_index = 0
    progress_interval = max(
        1,
        round(30.0 * UPDATE_HZ) if realtime_paced else updates // 20,
    )
    for update_index in range(updates):
        deadline += 1.0 / UPDATE_HZ
        if realtime_paced:
            remaining_s = deadline - time.monotonic()
            if remaining_s > 0.0:
                time.sleep(remaining_s)
            wakeup_jitter_ms[update_index] = max(
                0.0,
                1000.0 * (time.monotonic() - deadline),
            )

        sequence = sequences[sequence_index]
        sample = sequence[sample_index]
        if sample_index == 0:
            for observer in observers.values():
                observer.reset(sample.velocity)
        for name, observer in observers.items():
            wall_started = time.perf_counter_ns()
            cpu_started = time.process_time_ns()
            observer.update(sample.velocity, sample.nominal_acceleration)
            cpu_durations[name][update_index] = (
                time.process_time_ns() - cpu_started
            ) * 1e-6
            wall_durations[name][update_index] = (
                time.perf_counter_ns() - wall_started
            ) * 1e-6
        sample_index += 1
        if sample_index == len(sequence):
            sample_index = 0
            sequence_index = (sequence_index + 1) % len(sequences)
        if (update_index + 1) % progress_interval == 0 or update_index + 1 == updates:
            print(
                f"WISE soak {100.0 * (update_index + 1) / updates:6.2f}%",
                flush=True,
            )

    wall_duration_s = time.monotonic() - wall_start
    cpu_duration_s = time.process_time() - cpu_start
    gc.collect()
    memory_after = tracemalloc.get_traced_memory()[0]
    tracemalloc.stop()
    wall_metrics = {
        name: _summarize(values) for name, values in wall_durations.items()
    }
    cpu_metrics = {
        name: _summarize(values) for name, values in cpu_durations.items()
    }
    limits = {
        "HGDO": {"average_ms": 0.5, "p99_ms": 1.0, "worst_ms": 1.5},
        "UIO": {"average_ms": 1.0, "p99_ms": 2.0, "worst_ms": 2.5},
    }
    observer_pass = {
        name: (
            cpu_metrics[name]["average_ms"] < gate["average_ms"]
            and cpu_metrics[name]["p99_ms"] < gate["p99_ms"]
            and cpu_metrics[name]["worst_ms"] < gate["worst_ms"]
            and wall_metrics[name]["deadline_misses_10ms"] == 0
        )
        for name, gate in limits.items()
    }
    schedule_misses = (
        sum(value >= 10.0 for value in wakeup_jitter_ms)
        if realtime_paced else 0
    )
    memory_growth_bytes = max(0, memory_after - memory_before)
    resource_pass = (
        all(observer_pass.values())
        and memory_growth_bytes <= 65536
    )
    current_scheduler_pass = (
        realtime_paced
        and wall_duration_s >= CERTIFICATION_DURATION_S
        and 95.0 <= updates / wall_duration_s <= 105.0
        and schedule_misses == 0
    )
    reused_scheduler_pass = bool(
        scheduler_evidence
        and float(scheduler_evidence.get("actual_duration_s", 0.0))
        >= CERTIFICATION_DURATION_S
        and 95.0 <= float(scheduler_evidence.get("effective_rate_hz", 0.0)) <= 105.0
        and int(scheduler_evidence.get("schedule_deadline_misses_10ms", -1)) == 0
    )
    certification_pass = (
        resource_pass
        and duration_s >= CERTIFICATION_DURATION_S
        and (current_scheduler_pass or reused_scheduler_pass)
    )
    return {
        "status": (
            "WISE_HOVER_SOAK_PASS"
            if certification_pass
            else "WISE_HOVER_SOAK_SMOKE_PASS"
            if resource_pass
            else "WISE_HOVER_SOAK_FAIL"
        ),
        "pass": resource_pass,
        "certification_pass": certification_pass,
        "realtime_paced": realtime_paced,
        "requested_duration_s": duration_s,
        "actual_duration_s": wall_duration_s,
        "certification_duration_s": CERTIFICATION_DURATION_S,
        "updates": updates,
        "effective_rate_hz": (
            updates / wall_duration_s if realtime_paced else UPDATE_HZ
        ),
        "cpu_percent_one_core": 100.0 * cpu_duration_s / wall_duration_s,
        "wakeup_jitter_p99_ms": (
            sorted(wakeup_jitter_ms)[int(0.99 * (updates - 1))]
            if realtime_paced else None
        ),
        "schedule_deadline_misses_10ms": schedule_misses,
        "scheduler_evidence_reused": reused_scheduler_pass,
        "memory_growth_bytes": memory_growth_bytes,
        "observer_pass": observer_pass,
        "observer_cpu_metrics": cpu_metrics,
        "observer_wall_metrics": wall_metrics,
        "runtime_limits": limits,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run a real-time paced WISE HOVER soak benchmark.",
    )
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--reports-dir", required=True, type=Path)
    parser.add_argument("--duration-s", type=float, default=CERTIFICATION_DURATION_S)
    parser.add_argument("--accelerated", action="store_true")
    parser.add_argument("--scheduler-report", type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    scheduler_evidence = (
        json.loads(args.scheduler_report.read_text())
        if args.scheduler_report else None
    )
    report = run_soak(
        args.dataset_root,
        args.reports_dir,
        args.duration_s,
        realtime_paced=not args.accelerated,
        scheduler_evidence=scheduler_evidence,
    )
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")
    raise SystemExit(0 if report["pass"] else 2)


if __name__ == "__main__":
    main()
