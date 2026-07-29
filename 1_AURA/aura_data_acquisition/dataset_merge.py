from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
import shutil
import tempfile
from collections import defaultdict
from pathlib import Path
from typing import Any, Iterable

from .common import (
    atomic_replace_directory,
    load_yaml,
    package_share,
    sha256_file,
    stage_specs,
    write_json,
    write_yaml,
)

DERIVED_COLUMNS = [
    "aura_stage",
    "aura_dataset_split",
    "aura_mode",
    "aura_wind_active_label",
    "aura_wind_direction_rad",
    "aura_wind_direction_bin_8",
    "aura_wind_level",
    "aura_usable",
]
MIN_ACTIVE_FORCE_N = 0.05


def _float(row: dict[str, str], key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def _bool(row: dict[str, str], key: str) -> bool:
    return str(row.get(key, "")).strip().lower() in {"1", "true", "yes"}


def _wind_level(force: float) -> str:
    if force < 0.05:
        return "calm"
    if force < 1.0:
        return "weak"
    if force < 2.2:
        return "medium"
    return "strong"


def _derive(row: dict[str, str], stage: str, dataset_split: str) -> dict[str, str]:
    mode = "HOVER" if str(row.get("control_mode", "")).lower() == "position_hold" else "MOVING"
    fx = _float(row, "injected_force_body_x_n", _float(row, "force_enu_x_n"))
    fy = _float(row, "injected_force_body_y_n", _float(row, "force_enu_y_n"))
    force = math.hypot(fx, fy)
    active = (
        force >= MIN_ACTIVE_FORCE_N
        and _float(row, "disturbance_envelope_gain", 1.0) > 0.01
    )
    angle = math.atan2(fy, fx) if active else 0.0
    bin8 = int(round((angle % (2 * math.pi)) / (math.pi / 4.0))) % 8 if active else -1
    hard_sat = _bool(row, "allocator_hard_saturation")
    telemetry = _bool(row, "actuator_telemetry_fresh")
    phase = str(row.get("phase", "")).lower()
    usable = phase in {"settle", "evaluate", "recovery"} and telemetry and not hard_sat
    return {
        "aura_stage": stage,
        "aura_dataset_split": dataset_split,
        "aura_mode": mode,
        "aura_wind_active_label": "1" if active else "0",
        "aura_wind_direction_rad": f"{angle:.12g}",
        "aura_wind_direction_bin_8": str(bin8),
        "aura_wind_level": _wind_level(force),
        "aura_usable": "1" if usable else "0",
    }


def _scenario_mode_maps(scenario_path: Path) -> dict[str, dict[str, Any]]:
    doc = load_yaml(scenario_path)
    result: dict[str, dict[str, Any]] = {}
    for scenario in doc.get("scenarios", []):
        result[str(scenario.get("id", ""))] = {
            "aura_mode": str(scenario.get("aura_mode", scenario.get("sage_mode", scenario.get("mission_role", "")))),
            "disturbance_class": str(scenario.get("disturbance_class", "")),
            "force_level_n": float(scenario.get("force_level_n", 0.0)),
        }
    return result


def _open_gzip_writer(path: Path, fieldnames: list[str]):
    path.parent.mkdir(parents=True, exist_ok=True)
    stream = gzip.open(path, "wt", newline="", encoding="utf-8", compresslevel=6)
    writer = csv.DictWriter(stream, fieldnames=fieldnames, extrasaction="ignore")
    writer.writeheader()
    return stream, writer


def _merge_control(
    sources: list[tuple[Path, str, str]],
    destination: Path,
    export_columns: list[str],
) -> dict[str, Any]:
    fieldnames = list(export_columns) + [c for c in DERIVED_COLUMNS if c not in export_columns]
    stream, writer = _open_gzip_writer(destination, fieldnames)
    rows = 0
    per_stage: dict[str, int] = defaultdict(int)
    try:
        for path, stage, split in sources:
            with path.open("r", newline="", encoding="utf-8") as src:
                reader = csv.DictReader(src)
                missing = [c for c in export_columns if c not in (reader.fieldnames or [])]
                if missing:
                    raise RuntimeError(f"Missing control columns in {path}: {missing[:20]}")
                for row in reader:
                    out = {key: row.get(key, "") for key in export_columns}
                    out.update(_derive(row, stage, split))
                    writer.writerow(out)
                    rows += 1
                    per_stage[stage] += 1
    finally:
        stream.close()
    return {"rows": rows, "per_stage": dict(per_stage), "sha256": sha256_file(destination)}


def _merge_generic(
    sources: list[tuple[Path, str, str, dict[str, dict[str, Any]]]],
    destination: Path,
    extra_columns: list[str],
) -> dict[str, Any]:
    first_header: list[str] | None = None
    stream = None
    writer = None
    rows = 0
    try:
        for path, stage, split, scenario_map in sources:
            with path.open("r", newline="", encoding="utf-8") as src:
                reader = csv.DictReader(src)
                header = list(reader.fieldnames or [])
                if first_header is None:
                    first_header = header
                    fieldnames = header + [c for c in extra_columns if c not in header]
                    stream, writer = _open_gzip_writer(destination, fieldnames)
                elif header != first_header:
                    raise RuntimeError(f"Header mismatch while merging {path}")
                assert writer is not None
                for row in reader:
                    sid = str(row.get("scenario_id", ""))
                    meta = scenario_map.get(sid, {})
                    row["aura_stage"] = stage
                    row["aura_dataset_split"] = split
                    row["aura_mode"] = str(meta.get("aura_mode", ""))
                    writer.writerow(row)
                    rows += 1
    finally:
        if stream is not None:
            stream.close()
    if first_header is None:
        return {"rows": 0, "sha256": ""}
    return {"rows": rows, "sha256": sha256_file(destination)}


def build_dataset(
    campaign_root: Path,
    current_dir: Path,
    config_path: Path,
    signal_map_path: Path,
    scenario_dir: Path,
    *,
    overwrite: bool,
) -> dict[str, Any]:
    config = load_yaml(config_path)
    signal_map = load_yaml(signal_map_path)
    if current_dir.exists() and not overwrite:
        raise RuntimeError(f"Output exists; use --overwrite: {current_dir}")
    temp_dir = current_dir.with_name(current_dir.name + ".building")
    if temp_dir.exists():
        shutil.rmtree(temp_dir)
    temp_dir.mkdir(parents=True)
    manifests = temp_dir / "manifests"
    reports = temp_dir / "reports"
    statistics = temp_dir / "statistics"
    manifests.mkdir()
    reports.mkdir()
    statistics.mkdir()
    export_columns = list(signal_map.get("export_control_columns", []))
    raw_manifest: list[dict[str, Any]] = []
    split_control: dict[str, list[tuple[Path, str, str]]] = defaultdict(list)
    split_generic: dict[str, dict[str, list[tuple[Path, str, str, dict[str, dict[str, Any]]]]]] = defaultdict(lambda: defaultdict(list))
    campaign_meta = load_yaml(campaign_root / "campaign.yaml") if (campaign_root / "campaign.yaml").is_file() else {}
    scenario_overrides = campaign_meta.get("scenario_files", {}) if isinstance(campaign_meta, dict) else {}
    active_stage_ids = set(campaign_meta.get("stages", [])) if isinstance(campaign_meta, dict) else set()
    for stage in stage_specs(config):
        if active_stage_ids and stage.id not in active_stage_ids:
            continue
        stage_dir = campaign_root / stage.id
        configured = Path(str(scenario_overrides.get(stage.id, scenario_dir / stage.scenario_file)))
        scenario_path = configured
        if not scenario_path.is_file():
            # Legacy SAGE campaigns stored absolute snapshot paths. After moving
            # the source folder to AURA, recover the immutable snapshot by basename.
            legacy_snapshot = campaign_root / "config" / configured.name
            if legacy_snapshot.is_file():
                scenario_path = legacy_snapshot
            else:
                package_scenario = scenario_dir / stage.scenario_file
                if package_scenario.is_file():
                    scenario_path = package_scenario
                else:
                    raise RuntimeError(
                        f"Scenario snapshot missing for {stage.id}: {configured}; "
                        f"also checked {legacy_snapshot} and {package_scenario}"
                    )
        scenario_map = _scenario_mode_maps(scenario_path)
        for vehicle in ("A", "B"):
            prefix = f"{stage.output_split}_{vehicle}_control"
            files = {
                "control": stage_dir / vehicle / f"{prefix}.csv",
                "imu": stage_dir / vehicle / f"{prefix}.imu.csv",
                "state": stage_dir / vehicle / f"{prefix}.state.csv",
                "events": stage_dir / vehicle / f"{prefix}.events.csv",
                "trials": stage_dir / vehicle / f"{prefix}.trials.csv",
            }
            for kind, path in files.items():
                if not path.is_file() or path.stat().st_size == 0:
                    raise RuntimeError(f"Missing raw file: {path}")
                raw_manifest.append({
                    "stage": stage.id, "vehicle": vehicle, "kind": kind,
                    "path": str(path), "bytes": path.stat().st_size,
                    "sha256": sha256_file(path),
                })
            split_control[stage.dataset_split].append((files["control"], stage.id, stage.dataset_split))
            for kind in ("imu", "state", "events", "trials"):
                split_generic[stage.dataset_split][kind].append((files[kind], stage.id, stage.dataset_split, scenario_map))
    summary: dict[str, Any] = {"campaign_root": str(campaign_root), "splits": {}, "raw_files": len(raw_manifest)}
    for split, sources in split_control.items():
        split_dir = temp_dir / split
        split_dir.mkdir(parents=True, exist_ok=True)
        result = {"control": _merge_control(sources, split_dir / "aura_control.csv.gz", export_columns)}
        for kind, generic_sources in split_generic[split].items():
            result[kind] = _merge_generic(
                generic_sources,
                split_dir / f"aura_{kind}.csv.gz",
                ["aura_stage", "aura_dataset_split", "aura_mode"],
            )
        summary["splits"][split] = result
    write_json(manifests / "raw_manifest.json", raw_manifest)
    write_json(manifests / "dataset_manifest.json", summary)
    write_yaml(manifests / "build_contract.yaml", {
        "package": "aura_data_acquisition",
        "wind_only": True,
        "vibration_features_exported": False,
        "raw_imu_kept": True,
        "config_sha256": sha256_file(config_path),
        "signal_map_sha256": sha256_file(signal_map_path),
    })
    atomic_replace_directory(temp_dir, current_dir)
    return summary


def build_validated_dataset(
    campaign_root: Path,
    current_dir: Path,
    config_path: Path,
    signal_map_path: Path,
    scenario_dir: Path,
    thresholds_path: Path,
    profile: str,
    *,
    overwrite: bool,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Build and validate a candidate before publishing it as data/current."""
    if current_dir.exists() and not overwrite:
        raise RuntimeError(f"Output exists; use --overwrite: {current_dir}")
    candidate = current_dir.with_name(current_dir.name + ".candidate")
    if candidate.exists():
        shutil.rmtree(candidate)
    try:
        summary = build_dataset(
            campaign_root, candidate, config_path, signal_map_path,
            scenario_dir, overwrite=True,
        )
        from .dataset_validate import validate_dataset
        validation = validate_dataset(candidate, thresholds_path, profile=profile)
        if not validation["pass"]:
            shutil.rmtree(candidate)
            return summary, validation
        atomic_replace_directory(candidate, current_dir)
        return summary, validate_dataset(current_dir, thresholds_path, profile=profile)
    except Exception:
        if candidate.exists():
            shutil.rmtree(candidate)
        raise


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--campaign-root", required=True)
    parser.add_argument("--output", default="/home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA/data/current")
    parser.add_argument("--config", default=str(package_share() / "config/aura_collection.yaml"))
    parser.add_argument("--signal-map", default=str(package_share() / "config/signal_map.yaml"))
    parser.add_argument("--scenario-dir", default=str(package_share() / "scenarios"))
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    result = build_dataset(
        Path(args.campaign_root).expanduser().resolve(),
        Path(args.output).expanduser().resolve(),
        Path(args.config).expanduser().resolve(),
        Path(args.signal_map).expanduser().resolve(),
        Path(args.scenario_dir).expanduser().resolve(),
        overwrite=args.overwrite,
    )
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
