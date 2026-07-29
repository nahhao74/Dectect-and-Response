from __future__ import annotations

import argparse
import json
import os
import shutil
from pathlib import Path
from typing import Any

from .common import gib, load_yaml, package_share, stage_specs, subset_scenarios
from .cpu_affinity import build_plan


def _which(name: str) -> bool:
    return shutil.which(name) is not None


def run_preflight(
    config_path: Path,
    scenario_dir: Path,
    profile: str,
    thresholds_path: Path | None = None,
    stages_filter: set[str] | None = None,
) -> dict[str, Any]:
    config = load_yaml(config_path)
    checks: list[dict[str, Any]] = []
    def add(check_id: str, passed: bool, evidence: Any) -> None:
        checks.append({"id": check_id, "pass": bool(passed), "evidence": evidence})
    for command in ("ros2", "python3"):
        add(f"COMMAND_{command.upper()}", _which(command), shutil.which(command) or "missing")
    try:
        from .collector import main as collector_main
        from .dataset_contract_v7 import validate_scenario_document
    except Exception as exc:
        collector_main = None
        validate_scenario_document = None
        add("AURA_RUNTIME", False, repr(exc))
    else:
        add("AURA_RUNTIME", callable(collector_main), "local collector and scenario contract importable")
    px4_dir = Path(str(config["px4_dir"])).expanduser()
    add("PX4_DIR", px4_dir.is_dir(), str(px4_dir))
    add("PX4_SITL_BINARY", (px4_dir / "build/px4_sitl_default/bin/px4").is_file(), str(px4_dir / "build/px4_sitl_default/bin/px4"))
    model_sdf = px4_dir / "Tools/simulation/gz/models/sparrow_6cam/model.sdf"
    add("VEHICLE_MODEL_SDF", model_sdf.is_file(), str(model_sdf))
    identity = {
        "vehicle_mass_kg": config.get("vehicle_mass_kg"),
        "payload_mass_kg": config.get("payload_mass_kg"),
        "sensor_calibration_policy": config.get("sensor_calibration_policy"),
        "expected_timestamp_domain": config.get("expected_timestamp_domain"),
        "coordinate_frame_contract": config.get("coordinate_frame_contract"),
    }
    try:
        masses_valid = (
            float(identity["vehicle_mass_kg"]) > 0.0
            and float(identity["payload_mass_kg"]) >= 0.0
        )
    except (TypeError, ValueError):
        masses_valid = False
    identity_valid = (
        masses_valid
        and bool(identity["sensor_calibration_policy"])
        and identity["expected_timestamp_domain"] in {"boot", "epoch"}
        and identity["coordinate_frame_contract"] == "body_flu"
    )
    add("FROZEN_SYSTEM_IDENTITY", identity_valid, identity)
    data_root = Path(str(config["data_root"])).expanduser()
    data_root.mkdir(parents=True, exist_ok=True)
    disk = shutil.disk_usage(data_root)
    thresholds = load_yaml(thresholds_path or (package_share() / "config/quality_thresholds.yaml"))["online"]
    add("DISK_FREE", gib(disk.free) >= float(thresholds["minimum_free_gib"]), {"free_gib": gib(disk.free), "minimum_gib": thresholds["minimum_free_gib"]})
    profile_cfg = config.get("profiles", {}).get(profile)
    add("PROFILE", isinstance(profile_cfg, dict), profile)
    scenario_errors: dict[str, Any] = {}
    maximum = int((profile_cfg or {}).get("maximum_runs_per_vehicle_per_stage", 0))
    for stage in stage_specs(config):
        if stages_filter and stage.id not in stages_filter:
            continue
        path = scenario_dir / stage.scenario_file
        if not path.is_file():
            scenario_errors[stage.id] = "missing"
            continue
        doc = subset_scenarios(load_yaml(path), maximum)
        vibration = [s.get("id") for s in doc.get("scenarios", []) if "vibration" in str(s.get("disturbance_class", "")).lower()]
        errors = validate_scenario_document(doc) if validate_scenario_document else ["local validator unavailable"]
        if vibration:
            errors.append(f"vibration scenarios present: {vibration[:5]}")
        if errors:
            scenario_errors[stage.id] = errors[:20]
    add("SCENARIOS", not scenario_errors, scenario_errors or "all wind-only scenario documents valid")
    plan = build_plan().as_dict()
    add("CPU_AFFINITY", bool(plan.get("workload_all")), plan)
    power_method = "powerprofilesctl" if _which("powerprofilesctl") else ("cpupower" if _which("cpupower") else "sysfs_if_writable")
    add("POWER_PROFILE_METHOD", True, power_method)
    passed = all(check["pass"] for check in checks)
    return {"pass": passed, "status": "AURA_PREFLIGHT_PASS" if passed else "AURA_PREFLIGHT_FAIL", "checks": checks}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(package_share() / "config/aura_collection.yaml"))
    parser.add_argument("--scenario-dir", default=str(package_share() / "scenarios"))
    parser.add_argument("--thresholds", default=str(package_share() / "config/quality_thresholds.yaml"))
    parser.add_argument("--profile", choices=["smoke", "core", "full"], default="full")
    args = parser.parse_args()
    result = run_preflight(Path(args.config), Path(args.scenario_dir), args.profile, Path(args.thresholds))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["pass"] else 2)


if __name__ == "__main__":
    main()
