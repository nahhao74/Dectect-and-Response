from __future__ import annotations

import csv
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping

import yaml

PACKAGE_NAME = "aura_data_acquisition"


def load_yaml(path: Path | str) -> dict[str, Any]:
    p = Path(path).expanduser().resolve()
    doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    if not isinstance(doc, dict):
        raise ValueError(f"YAML root must be a mapping: {p}")
    return doc


def write_yaml(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(dict(value), sort_keys=False), encoding="utf-8")


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, sort_keys=True), encoding="utf-8")


def sha256_file(path: Path, chunk_size: int = 1024 * 1024) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        while True:
            chunk = stream.read(chunk_size)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def directory_size_bytes(root: Path) -> int:
    total = 0
    if not root.exists():
        return 0
    for dirpath, _, filenames in os.walk(root):
        for name in filenames:
            try:
                total += (Path(dirpath) / name).stat().st_size
            except FileNotFoundError:
                pass
    return total


def gib(value: int | float) -> float:
    return float(value) / (1024.0 ** 3)


def mib(value: int | float) -> float:
    return float(value) / (1024.0 ** 2)


def finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def percentile(values: Iterable[float], q: float) -> float:
    values = sorted(float(v) for v in values)
    if not values:
        return float("nan")
    if len(values) == 1:
        return values[0]
    q = min(1.0, max(0.0, q))
    index = q * (len(values) - 1)
    lo = int(math.floor(index))
    hi = int(math.ceil(index))
    if lo == hi:
        return values[lo]
    alpha = index - lo
    return values[lo] * (1.0 - alpha) + values[hi] * alpha


def package_share() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(PACKAGE_NAME)).resolve()
    except Exception:
        return Path(__file__).resolve().parents[1]


def source_root_from_config(config: Mapping[str, Any]) -> Path:
    return Path(str(config["data_root"])).expanduser().resolve().parent


def run_checked(
    command: list[str],
    *,
    env: Mapping[str, str] | None = None,
    cwd: Path | None = None,
    stdout: int | Any = subprocess.PIPE,
    stderr: int | Any = subprocess.STDOUT,
    timeout: float | None = None,
) -> subprocess.CompletedProcess[str]:
    result = subprocess.run(
        command,
        env=dict(os.environ, **(dict(env or {}))),
        cwd=str(cwd) if cwd else None,
        stdout=stdout,
        stderr=stderr,
        text=True,
        timeout=timeout,
        check=False,
    )
    if result.returncode != 0:
        output = (result.stdout or "").strip()
        raise RuntimeError(
            f"Command failed ({result.returncode}): {' '.join(command)}"
            + (f"\n{output[-4000:]}" if output else "")
        )
    return result


def scenario_counts(document: Mapping[str, Any]) -> dict[str, int]:
    counts = {"A": 0, "B": 0, "total_runs": 0}
    for scenario in document.get("scenarios", []):
        assignment = str(scenario.get("assignment", "")).upper()
        if assignment in {"A", "OVERLAP"}:
            counts["A"] += 1
            counts["total_runs"] += 1
        if assignment in {"B", "OVERLAP"}:
            counts["B"] += 1
            counts["total_runs"] += 1
    return counts


def completed_scenarios(trials_path: Path) -> set[str]:
    result: set[str] = set()
    if not trials_path.is_file() or trials_path.stat().st_size == 0:
        return result
    with trials_path.open("r", newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            aborted = str(row.get("aborted", "")).strip().lower()
            if aborted in {"", "0", "false"}:
                sid = str(row.get("scenario_id", "")).strip()
                if sid:
                    result.add(sid)
    return result


def subset_scenarios(
    document: Mapping[str, Any],
    maximum_runs_per_vehicle: int,
) -> dict[str, Any]:
    result = dict(document)
    scenarios = list(document.get("scenarios", []))
    if maximum_runs_per_vehicle <= 0:
        result["scenarios"] = scenarios
    else:
        kept: list[dict[str, Any]] = []
        counts = {"A": 0, "B": 0}
        for scenario in scenarios:
            assignment = str(scenario.get("assignment", "")).upper()
            needed = []
            if assignment in {"A", "OVERLAP"}:
                needed.append("A")
            if assignment in {"B", "OVERLAP"}:
                needed.append("B")
            if needed and all(counts[v] >= maximum_runs_per_vehicle for v in needed):
                continue
            if any(counts[v] >= maximum_runs_per_vehicle for v in needed):
                continue
            kept.append(dict(scenario))
            for v in needed:
                counts[v] += 1
        result["scenarios"] = kept
    result["expected_scenario_count"] = len(result["scenarios"])
    assignments = {"A": 0, "B": 0, "OVERLAP": 0}
    for scenario in result["scenarios"]:
        a = str(scenario.get("assignment", "")).upper()
        if a in assignments:
            assignments[a] += 1
    result["expected_assignments"] = assignments
    return result


@dataclass(frozen=True)
class StageSpec:
    id: str
    scenario_file: str
    output_split: str
    dataset_split: str


def stage_specs(config: Mapping[str, Any]) -> list[StageSpec]:
    return [StageSpec(**item) for item in config.get("stages", [])]


def atomic_replace_directory(temp_dir: Path, final_dir: Path) -> None:
    backup = final_dir.with_name(final_dir.name + ".old")
    if backup.exists():
        shutil.rmtree(backup)
    if final_dir.exists():
        final_dir.rename(backup)
    temp_dir.rename(final_dir)
    if backup.exists():
        shutil.rmtree(backup)
