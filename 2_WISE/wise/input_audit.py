from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
import os
import statistics
import tempfile
from collections import defaultdict
from pathlib import Path
from typing import Any

import yaml


REQUIRED_COLUMNS = {
    "record_time_s",
    "source_vehicle",
    "flight_id",
    "scenario_id",
    "aura_mode",
    "aura_usable",
    "vx_m_s",
    "vy_m_s",
    "roll_rad",
    "pitch_rad",
    "yaw_rad",
    "position_v_xy_valid",
    "actuator_telemetry_fresh",
    "allocator_hard_saturation",
    "vehicle_thrust_setpoint_x",
    "vehicle_thrust_setpoint_y",
    "vehicle_thrust_setpoint_z",
    "vehicle_thrust_setpoint_norm",
}
NUMERIC_COLUMNS = {
    "record_time_s",
    "vx_m_s",
    "vy_m_s",
    "roll_rad",
    "pitch_rad",
    "yaw_rad",
    "vehicle_thrust_setpoint_x",
    "vehicle_thrust_setpoint_y",
    "vehicle_thrust_setpoint_z",
    "vehicle_thrust_setpoint_norm",
}


def audit_split(path: Path) -> dict[str, Any]:
    groups: dict[tuple[str, str, str], list[float]] = defaultdict(list)
    rows = invalid = duplicates = reversals = 0
    vehicles: set[str] = set()
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        missing = sorted(REQUIRED_COLUMNS - set(reader.fieldnames or []))
        if missing:
            return {"path": str(path), "pass": False, "missing_columns": missing}
        previous: dict[tuple[str, str, str], float] = {}
        for row in reader:
            if row["aura_mode"] != "HOVER" or row["aura_usable"] != "1":
                continue
            rows += 1
            key = (row["source_vehicle"], row["flight_id"], row["scenario_id"])
            vehicles.add(row["source_vehicle"])
            try:
                values = [float(row[name]) for name in NUMERIC_COLUMNS]
            except (TypeError, ValueError):
                invalid += 1
                continue
            if not all(math.isfinite(value) for value in values):
                invalid += 1
                continue
            timestamp = float(row["record_time_s"])
            old = previous.get(key)
            if old is not None:
                duplicates += int(timestamp == old)
                reversals += int(timestamp < old)
            previous[key] = timestamp
            groups[key].append(timestamp)

    rates = [
        (len(times) - 1) / (times[-1] - times[0])
        for times in groups.values()
        if len(times) > 1 and times[-1] > times[0]
    ]
    rate_median = statistics.median(rates) if rates else 0.0
    passed = bool(
        rows
        and invalid == 0
        and duplicates == 0
        and reversals == 0
        and 90.0 <= rate_median <= 110.0
    )
    return {
        "path": str(path),
        "pass": passed,
        "hover_rows": rows,
        "vehicles": sorted(vehicles),
        "invalid_rows": invalid,
        "timestamp_duplicates": duplicates,
        "timestamp_reversals": reversals,
        "scenario_streams": len(groups),
        "control_rate_median_hz": rate_median,
    }


def audit_inputs(dataset_root: Path, manifest_path: Path) -> dict[str, Any]:
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    vehicle = manifest["target_vehicle"]
    splits = {
        split: audit_split(dataset_root / split / "aura_control.csv.gz")
        for split in ("train", "validation", "test")
    }
    offline_ready = all(result["pass"] for result in splits.values())
    runtime_blockers = [
        "AURA has no live detector output contract/node yet",
        "landed state is not present in the merged replay schema",
        "thrust-setpoint delay/map is not calibrated for nominal dynamics",
    ]
    return {
        "status": (
            "WISE_HOVER_OFFLINE_INPUT_PASS"
            if offline_ready else "WISE_HOVER_OFFLINE_INPUT_FAIL"
        ),
        "offline_replay_ready": offline_ready,
        "runtime_ready": False,
        "scope": {"mode": "HOVER", "moving_deferred": True},
        "disturbance_contract": {
            "quantity": "horizontal lumped disturbance acceleration",
            "unit": "m/s^2",
            "frame": "NED",
            "sign": "positive estimate increases NED horizontal acceleration",
        },
        "sampling": {"observer_hz": 100.0, "dt_s": 0.01},
        "vehicle": {
            "model": vehicle["model_name"],
            "mass_kg": float(vehicle["simulated_total_mass_kg"]),
            "mass_source": vehicle["source"],
            "payload_mass_kg": float(manifest["payload_mass_kg"]),
            "battery_modeling": False,
        },
        "signals": {
            "velocity_xy": {"columns": ["vx_m_s", "vy_m_s"], "frame": "NED"},
            "attitude": {
                "columns": ["roll_rad", "pitch_rad", "yaw_rad"],
                "frame": "PX4 NED/FRD convention",
            },
            "thrust_setpoint": {
                "columns": [
                    "vehicle_thrust_setpoint_x",
                    "vehicle_thrust_setpoint_y",
                    "vehicle_thrust_setpoint_z",
                ],
                "frame": "body FRD",
                "calibration_status": "pending",
            },
            "aura_context": {"mode": "aura_mode", "quality": "aura_usable"},
        },
        "prohibited_runtime_inputs": [
            "force_enu_*",
            "injected_force_body_*",
            "aura_wind_active_label",
        ],
        "splits": splits,
        "runtime_blockers": runtime_blockers,
    }


def write_json_atomic(path: Path, value: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        "w", dir=path.parent, delete=False, encoding="utf-8",
    ) as stream:
        json.dump(value, stream, indent=2)
        stream.write("\n")
        temporary = Path(stream.name)
    os.replace(temporary, path)


def main() -> None:
    parser = argparse.ArgumentParser(description="Audit AURA inputs for WISE HOVER.")
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = audit_inputs(args.dataset_root, args.manifest)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")


if __name__ == "__main__":
    main()
