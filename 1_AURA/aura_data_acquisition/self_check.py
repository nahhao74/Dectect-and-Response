from __future__ import annotations

import argparse
import json
import py_compile
from pathlib import Path

from .common import load_yaml, package_share, stage_specs


def run_self_check(root: Path) -> dict:
    checks = []
    def add(check_id: str, passed: bool, evidence):
        checks.append({"id": check_id, "pass": bool(passed), "evidence": evidence})
    for path in sorted((root / "aura_data_acquisition").glob("*.py")):
        try:
            py_compile.compile(str(path), doraise=True)
            add(f"COMPILE_{path.name}", True, "PASS")
        except Exception as exc:
            add(f"COMPILE_{path.name}", False, repr(exc))
    add("PACKAGE_XML", (root / "package.xml").is_file(), str(root / "package.xml"))
    add("SINGLE_SOURCE_POLICY", (root / "SOURCE_POLICY.yaml").is_file(), "single_source_overwrite")
    config = load_yaml(root / "config/aura_collection.yaml")
    configured_root = Path(str(config.get("project_root", ""))).expanduser().resolve()
    add("PROJECT_ROOT_CONTRACT", configured_root == root.resolve(), {"configured": str(configured_root), "actual": str(root.resolve())})
    configured_data_root = Path(str(config.get("data_root", ""))).expanduser().resolve()
    add("DATA_ROOT_CONTRACT", configured_data_root == root.resolve() / "data", {"configured": str(configured_data_root), "expected": str(root.resolve() / "data")})
    try:
        from .dataset_contract_v7 import validate_scenario_document
    except Exception as exc:
        validate_scenario_document = None
        add("RUNTIME_IMPORT", False, repr(exc))
    else:
        add("RUNTIME_IMPORT", True, "PASS")
    for stage in stage_specs(config):
        path = root / "scenarios" / stage.scenario_file
        if not path.is_file():
            add(f"SCENARIO_{stage.id}", False, "missing")
            continue
        document = load_yaml(path)
        errors = validate_scenario_document(document) if validate_scenario_document else ["validator missing"]
        scenarios = list(document.get("scenarios", []))
        vibration = [s.get("id") for s in scenarios if "vibration" in str(s.get("disturbance_class", "")).lower()]
        if vibration:
            errors.append(f"vibration:{vibration[:5]}")
        invalid_modes = [s.get("id") for s in scenarios if str(s.get("aura_mode", "")).upper() not in {"HOVER", "MOVING"}]
        if invalid_modes:
            errors.append(f"invalid_aura_mode:{invalid_modes[:5]}")
        non_horizontal = []
        nonzero_torque = []
        for scenario in scenarios:
            for event in (scenario.get("disturbance", {}) or {}).get("events", []) or []:
                force = list(event.get("force_n", [0.0, 0.0, 0.0]))
                torque = list(event.get("torque_nm", [0.0, 0.0, 0.0]))
                if len(force) >= 3 and abs(float(force[2])) > 1e-9:
                    non_horizontal.append(scenario.get("id"))
                if any(abs(float(v)) > 1e-9 for v in torque):
                    nonzero_torque.append(scenario.get("id"))
        if non_horizontal:
            errors.append(f"vertical_force:{non_horizontal[:5]}")
        if nonzero_torque:
            errors.append(f"torque_disturbance:{nonzero_torque[:5]}")
        add(f"SCENARIO_{stage.id}", not errors, errors or len(scenarios))
    passed = all(item["pass"] for item in checks)
    return {"pass": passed, "status": "AURA_SELF_CHECK_PASS" if passed else "AURA_SELF_CHECK_FAIL", "checks": checks}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default=str(package_share()))
    args = parser.parse_args()
    result = run_self_check(Path(args.root).resolve())
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["pass"] else 2)


if __name__ == "__main__":
    main()
