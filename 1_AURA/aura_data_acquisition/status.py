from __future__ import annotations

import argparse
import json
from pathlib import Path

from .common import completed_scenarios, load_yaml, package_share, scenario_counts, stage_specs


def campaign_status(campaign_root: Path, config_path: Path) -> dict:
    config = load_yaml(config_path)
    campaign = load_yaml(campaign_root / "campaign.yaml") if (campaign_root / "campaign.yaml").is_file() else {}
    scenario_files = campaign.get("scenario_files", {}) if isinstance(campaign, dict) else {}
    stages = []
    total_expected = 0
    total_completed = 0
    active_stage_ids = set(campaign.get("stages", [])) if isinstance(campaign, dict) else set()
    for spec in stage_specs(config):
        if active_stage_ids and spec.id not in active_stage_ids:
            continue
        scenario_path = Path(scenario_files.get(spec.id, package_share() / "scenarios" / spec.scenario_file))
        document = load_yaml(scenario_path)
        counts = scenario_counts(document)
        completed = 0
        by_vehicle = {}
        for vehicle in ("A", "B"):
            path = campaign_root / spec.id / vehicle / f"{spec.output_split}_{vehicle}_control.trials.csv"
            c = len(completed_scenarios(path))
            by_vehicle[vehicle] = {"completed": c, "expected": counts[vehicle]}
            completed += c
        expected = counts["total_runs"]
        total_expected += expected
        total_completed += completed
        stages.append({"id": spec.id, "completed": completed, "expected": expected, "percent": 100.0 * completed / expected if expected else 100.0, "vehicles": by_vehicle})
    return {"campaign_root": str(campaign_root), "completed": total_completed, "expected": total_expected, "percent": 100.0 * total_completed / total_expected if total_expected else 0.0, "stages": stages}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--campaign-root", required=True)
    parser.add_argument("--config", default=str(package_share() / "config/aura_collection.yaml"))
    args = parser.parse_args()
    print(json.dumps(campaign_status(Path(args.campaign_root).expanduser().resolve(), Path(args.config)), indent=2))


if __name__ == "__main__":
    main()
