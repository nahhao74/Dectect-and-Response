import csv
from pathlib import Path

import yaml

from scripts.hover_capability_report import build_report


def test_report_separates_motor_limit_from_pass_to_maximum(tmp_path: Path):
    config_dir = tmp_path / "config"
    trials_dir = tmp_path / "05_validation" / "A"
    config_dir.mkdir()
    trials_dir.mkdir(parents=True)
    (config_dir / "scenarios_aura_validation.yaml").write_text(
        yaml.safe_dump({"scenarios": [
            {"id": "HCP001", "assignment": "A", "disturbance_axis": "0deg", "force_level_n": 10.0},
            {"id": "HCP002", "assignment": "A", "disturbance_axis": "90deg", "force_level_n": 10.0},
        ]}),
        encoding="utf-8",
    )
    fields = [
        "scenario_id", "vehicle", "capability_limit_reached",
        "capability_limit_code", "capability_limit_force_n",
        "capability_limit_motor_headroom", "capability_limit_tracking_error",
        "aborted", "abort_reason",
    ]
    with (trials_dir / "validation_A_control.trials.csv").open(
        "w", newline="", encoding="utf-8",
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows([
            {
                "scenario_id": "HCP001", "vehicle": "A",
                "capability_limit_reached": 1, "capability_limit_code": 2,
                "capability_limit_force_n": 7.4,
                "capability_limit_motor_headroom": 0.03,
                "capability_limit_tracking_error": 0.4, "aborted": 0,
            },
            {
                "scenario_id": "HCP002", "vehicle": "A",
                "capability_limit_reached": 0, "capability_limit_code": 0,
                "capability_limit_force_n": 0.0,
                "capability_limit_motor_headroom": 1.0,
                "capability_limit_tracking_error": 0.0, "aborted": 0,
            },
        ])

    summary = build_report(tmp_path)["summary"]

    assert summary["motor_saturation_range_n"] == [7.4, 7.4]
    assert summary["first_confirmed_limit_n"] == 7.4
    assert summary["passed_to_maximum_force"] == 1
