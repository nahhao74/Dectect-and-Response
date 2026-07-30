#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import yaml


LIMIT_REASONS = {
    1: "allocator_unachievable_or_hard_saturation",
    2: "motor_headroom_exhausted",
    3: "position_hold_deviation",
    4: "velocity_tracking_loss",
}


def _number(row: dict[str, str], key: str) -> float:
    try:
        return float(row.get(key, 0.0))
    except (TypeError, ValueError):
        return 0.0


def build_report(campaign: Path) -> dict[str, Any]:
    scenarios: dict[str, dict[str, Any]] = {}
    for path in (campaign / "config").glob("*.yaml"):
        document = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        for scenario in document.get("scenarios", []):
            if str(scenario.get("id", "")).startswith("HCP"):
                scenarios[str(scenario["id"])] = scenario

    results = []
    for path in campaign.glob("*/*/*.trials.csv"):
        with path.open(newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                scenario_id = str(row.get("scenario_id", ""))
                if scenario_id not in scenarios:
                    continue
                code = int(_number(row, "capability_limit_code"))
                scenario = scenarios[scenario_id]
                results.append({
                    "scenario_id": scenario_id,
                    "vehicle": row.get("vehicle", scenario.get("assignment", "")),
                    "direction": scenario.get("disturbance_axis", ""),
                    "maximum_test_force_n": float(scenario.get("force_level_n", 0.0)),
                    "limit_reached": bool(int(_number(row, "capability_limit_reached"))),
                    "limit_code": code,
                    "limit_reason": LIMIT_REASONS.get(code, "none"),
                    "limit_force_n": _number(row, "capability_limit_force_n"),
                    "motor_headroom": _number(row, "capability_limit_motor_headroom"),
                    "position_error_m": _number(row, "capability_limit_tracking_error"),
                    "aborted": str(row.get("aborted", "")).lower() in {"1", "true"},
                    "abort_reason": row.get("abort_reason", ""),
                })

    results.sort(key=lambda item: (str(item["direction"]), str(item["vehicle"])))
    reached = [item for item in results if item["limit_reached"]]
    motor = [item for item in reached if item["limit_code"] in {1, 2}]
    drift = [item for item in reached if item["limit_code"] == 3]
    return {
        "campaign": str(campaign.resolve()),
        "results": results,
        "summary": {
            "completed_scenarios": len(results),
            "confirmed_limits": len(reached),
            "motor_saturation_limits": len(motor),
            "position_drift_limits": len(drift),
            "first_confirmed_limit_n": (
                min(item["limit_force_n"] for item in reached) if reached else None
            ),
            "motor_saturation_range_n": (
                [
                    min(item["limit_force_n"] for item in motor),
                    max(item["limit_force_n"] for item in motor),
                ]
                if motor else None
            ),
            "passed_to_maximum_force": sum(
                not item["limit_reached"] and not item["aborted"] for item in results
            ),
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("campaign", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = build_report(args.campaign.expanduser().resolve())
    if not report["results"]:
        raise SystemExit("No completed HCP capability trials found")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for item in report["results"]:
        result = (
            f"aborted {item['abort_reason']}"
            if item["aborted"]
            else f"{item['limit_force_n']:.3f}N {item['limit_reason']}"
            if item["limit_reached"]
            else f">={item['maximum_test_force_n']:.3f}N no_limit"
        )
        print(
            f"CAPABILITY_RESULT={item['scenario_id']} vehicle={item['vehicle']} "
            f"direction={item['direction']} result={result}"
        )
    print(f"CAPABILITY_SUMMARY={json.dumps(report['summary'], sort_keys=True)}")
    print(f"CAPABILITY_REPORT={args.output.resolve()}")


if __name__ == "__main__":
    main()
