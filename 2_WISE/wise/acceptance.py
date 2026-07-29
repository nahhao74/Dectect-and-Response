from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

from .input_audit import write_json_atomic


REPORT_FILES = {
    "input": "input_audit.json",
    "nominal_dynamics": "nominal_dynamics_report.json",
    "hgdo": "hgdo_tuning_report.json",
    "uio": "uio_tuning_report.json",
    "comparison": "observer_comparison_report.json",
    "robustness": "robustness_report.json",
    "runtime_shadow": "runtime_shadow_report.json",
    "soak": "soak_report.json",
}


def _provisional_observer(
    hgdo: dict[str, float],
    uio: dict[str, float],
) -> str:
    if (
        hgdo["event_recall"] >= uio["event_recall"]
        and hgdo["latency_median_ms"] < uio["latency_median_ms"]
        and hgdo["active_vector_rmse_m_s2"]
        <= 1.02 * uio["active_vector_rmse_m_s2"]
    ):
        return "HGDO"
    return "NO_CLEAR_WINNER"


def build_acceptance(reports_dir: Path) -> dict[str, Any]:
    paths = {
        name: reports_dir / filename for name, filename in REPORT_FILES.items()
    }
    reports = {
        name: json.loads(path.read_text()) for name, path in paths.items()
    }
    checks = {
        "offline_input": bool(reports["input"]["offline_replay_ready"]),
        "nominal_dynamics": bool(reports["nominal_dynamics"]["pass"]),
        "hgdo_replay": bool(reports["hgdo"]["pass"]),
        "uio_replay": bool(reports["uio"]["pass"]),
        "fair_runtime_comparison": all(
            reports["comparison"]["runtime_pass"].values()
        ),
        "robustness": bool(reports["robustness"]["pass"]),
        "gazebo_runtime_shadow": bool(reports["runtime_shadow"]["pass"]),
        "thirty_minute_soak": bool(reports["soak"]["certification_pass"]),
    }
    holdout = reports["comparison"]["holdout"]
    provisional = _provisional_observer(holdout["HGDO"], holdout["UIO"])
    passed = all(checks.values())
    runtime_directions = [
        metrics["direction_error_median_deg"]
        for topic, metrics in reports["runtime_shadow"]["estimate_metrics"].items()
        if "/hgdo/" in topic
    ]
    return {
        "status": (
            "WISE_HOVER_OPEN_LOOP_ACCEPTANCE_PASS"
            if passed else "WISE_HOVER_OPEN_LOOP_ACCEPTANCE_FAIL"
        ),
        "pass": passed,
        "scope": {
            "pipeline_stage": 2,
            "mode": "HOVER",
            "moving_deferred": True,
            "compensation_enabled": False,
        },
        "checks": checks,
        "official_selection": "NO_CLEAR_WINNER",
        "provisional_hover_observer": provisional,
        "selection_written": False,
        "pipeline_stage_2_complete": False,
        "remaining_before_stage_2_complete": [
            "MOVING observer development and validation",
            "closed-loop comparison through AEGIS before official selection",
        ],
        "known_limitations": [
            {
                "id": "WEAK_FORCE_DIRECTION_UAV_A",
                "evidence": (
                    f"maximum HGDO median direction error in the 0.5 N "
                    f"runtime shadow was {max(runtime_directions):.2f} deg"
                ),
                "policy": (
                    "do not interpret lumped-disturbance output as exact "
                    "wind direction at weak force"
                ),
            },
        ],
        "source_reports": {
            name: {
                "path": str(path),
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "status": reports[name]["status"],
            }
            for name, path in paths.items()
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Build the WISE HOVER open-loop acceptance report.",
    )
    parser.add_argument("--reports-dir", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = build_acceptance(args.reports_dir)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")
    raise SystemExit(0 if report["pass"] else 2)


if __name__ == "__main__":
    main()
