from __future__ import annotations

import argparse
import json
from pathlib import Path

from .common import load_yaml, package_share
from .dataset_merge import build_validated_dataset


def rebuild_campaign(
    campaign_root: Path,
    config_path: Path,
    signal_map_path: Path,
    scenario_dir: Path,
    thresholds_path: Path,
    profile: str,
) -> dict:
    config = load_yaml(config_path)
    current_dir = Path(str(config["data_root"])).expanduser().resolve() / "current"
    merge, validation = build_validated_dataset(
        campaign_root,
        current_dir,
        config_path,
        signal_map_path,
        scenario_dir,
        thresholds_path,
        profile,
        overwrite=True,
    )
    return {
        "campaign_root": str(campaign_root),
        "current_dir": str(current_dir),
        "merge": merge,
        "validation": validation,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Rebuild and validate AURA data from an existing raw campaign without rerunning Gazebo."
    )
    parser.add_argument("--campaign-root", default="")
    parser.add_argument("--campaign-id", default="")
    parser.add_argument("--profile", choices=["smoke", "core", "full"], default="smoke")
    parser.add_argument("--config", default=str(package_share() / "config/aura_collection.yaml"))
    parser.add_argument("--signal-map", default=str(package_share() / "config/signal_map.yaml"))
    parser.add_argument("--scenario-dir", default=str(package_share() / "scenarios"))
    parser.add_argument("--thresholds", default=str(package_share() / "config/quality_thresholds.yaml"))
    args = parser.parse_args()

    config_path = Path(args.config).expanduser().resolve()
    config = load_yaml(config_path)
    data_root = Path(str(config["data_root"])).expanduser().resolve()
    if args.campaign_root:
        campaign_root = Path(args.campaign_root).expanduser().resolve()
    elif args.campaign_id:
        campaign_root = data_root / "raw" / args.campaign_id
    else:
        parser.error("Provide --campaign-root or --campaign-id")
    if not campaign_root.is_dir():
        raise SystemExit(f"AURA_REBUILD_FAILED: missing campaign directory: {campaign_root}")

    result = rebuild_campaign(
        campaign_root,
        config_path,
        Path(args.signal_map).expanduser().resolve(),
        Path(args.scenario_dir).expanduser().resolve(),
        Path(args.thresholds).expanduser().resolve(),
        args.profile,
    )
    print(json.dumps(result, indent=2))
    validation = result["validation"]
    if validation["pass"]:
        print(f"{validation['status']}: {result['current_dir']}")
        raise SystemExit(0)
    print("AURA_REBUILD_FAILED_CHECKS:")
    for check in validation.get("failed_required_checks", []):
        print(f"- {check['id']}: {check['evidence']}")
    raise SystemExit(2)


if __name__ == "__main__":
    main()
