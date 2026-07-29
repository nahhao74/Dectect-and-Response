from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

from .common import finite, load_yaml, package_share, percentile, write_json


def _float(row: dict[str, str], key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def _bool(row: dict[str, str], key: str) -> bool:
    return str(row.get(key, "")).strip().lower() in {"1", "true", "yes"}


def _validate_split(path: Path, split: str, thresholds: dict[str, Any]) -> dict[str, Any]:
    result: dict[str, Any] = {
        "split": split,
        "path": str(path),
        "rows": 0,
        "vehicles": set(),
        "modes": set(),
        "wind_bins": set(),
        "force_levels": set(),
        "mode_class_vehicles": {},
        "nonfinite": 0,
        "timestamp_reverse": 0,
        "timestamp_duplicate": 0,
        "actuator_fresh": 0,
        "hard_saturation": 0,
        "usable": 0,
        "hover_total": 0,
        "hover_within": 0,
        "moving_total": 0,
        "moving_within": 0,
        "moving_steady_total": 0,
        "moving_steady_within": 0,
        "moving_diagnostics": {
            "vehicle": {},
            "wind_bin": {},
            "force_level": {},
            "disturbance_class": {},
            "command_group": {},
            "command_phase": {},
        },
        "vibration_rows": 0,
        "record_rates_hz": [],
        "errors": [],
    }
    critical = (
        "record_time_s", "vx_ref_body_flu_m_s", "vy_ref_body_flu_m_s",
        "vx_meas_body_flu_m_s", "vy_meas_body_flu_m_s", "x_m", "y_m",
        "roll_rad", "pitch_rad", "yaw_rad", "measured_accel_body_x_m_s2",
        "measured_accel_body_y_m_s2", "injected_force_body_x_n",
        "injected_force_body_y_n", "motor_headroom_min",
        "vehicle_attitude_setpoint_roll_rad",
        "vehicle_attitude_setpoint_pitch_rad",
        "vehicle_local_position_setpoint_accel_body_x_m_s2",
        "vehicle_local_position_setpoint_accel_body_y_m_s2",
        "motor_command_0", "motor_command_1", "motor_command_2", "motor_command_3",
    )
    last_by_key: dict[tuple[str, str], float] = {}
    first_last_count: dict[tuple[str, str], list[float]] = {}
    hover_cfg = thresholds["hover_position_error"]
    moving_cfg = thresholds["moving_velocity_error"]
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        headers = set(reader.fieldnames or [])
        required = set(critical) | {
            "source_vehicle", "scenario_id", "aura_mode", "aura_wind_active_label",
            "aura_wind_direction_bin_8", "aura_wind_level", "aura_usable",
            "actuator_telemetry_fresh", "allocator_hard_saturation",
            "position_hold_error_horizontal_m", "velocity_error_body_x_m_s",
            "velocity_error_body_y_m_s", "force_magnitude_n", "disturbance_class",
        }
        missing = sorted(required - headers)
        if missing:
            result["errors"].append(f"missing_columns:{missing}")
            return result
        for row in reader:
            result["rows"] += 1
            vehicle = str(row.get("source_vehicle", row.get("vehicle", ""))).strip().upper()
            mode = str(row.get("aura_mode", "")).strip().upper()
            scenario = str(row.get("scenario_id", ""))
            result["vehicles"].add(vehicle)
            result["modes"].add(mode)
            disturbance_class = str(
                row.get("disturbance_class", "unknown")
            ).strip().lower()
            mode_class_key = f"{mode}:{disturbance_class}"
            result["mode_class_vehicles"].setdefault(
                mode_class_key, set()
            ).add(vehicle)
            if "vibration" in str(row.get("disturbance_class", "")).lower():
                result["vibration_rows"] += 1
            if any(not finite(row.get(key)) for key in critical):
                result["nonfinite"] += 1
            t = _float(row, "record_time_s", float("nan"))
            key = (vehicle, scenario)
            if math.isfinite(t):
                previous = last_by_key.get(key)
                if previous is not None:
                    if t < previous:
                        result["timestamp_reverse"] += 1
                        continue
                    if t == previous:
                        result["timestamp_duplicate"] += 1
                        continue
                last_by_key[key] = t
                record = first_last_count.setdefault(key, [t, t, 0.0])
                record[1] = t
                record[2] += 1.0
            result["actuator_fresh"] += int(_bool(row, "actuator_telemetry_fresh"))
            result["hard_saturation"] += int(_bool(row, "allocator_hard_saturation"))
            usable = _bool(row, "aura_usable")
            result["usable"] += int(usable)
            active = _bool(row, "aura_wind_active_label")
            if active:
                try:
                    result["wind_bins"].add(int(row.get("aura_wind_direction_bin_8", -1)))
                except ValueError:
                    pass
                result["force_levels"].add(str(row.get("aura_wind_level", "")))
            force = _float(row, "force_magnitude_n")
            if usable and mode == "HOVER":
                allowed = min(float(hover_cfg["maximum_m"]), float(hover_cfg["base_m"]) + force * float(hover_cfg["per_force_n_m"]))
                error = abs(_float(row, "position_hold_error_horizontal_m"))
                result["hover_total"] += 1
                result["hover_within"] += int(error <= allowed)
            elif usable and mode == "MOVING":
                allowed = min(float(moving_cfg["maximum_m_s"]), float(moving_cfg["base_m_s"]) + force * float(moving_cfg["per_force_n_m_s"]))
                error = math.hypot(_float(row, "velocity_error_body_x_m_s"), _float(row, "velocity_error_body_y_m_s"))
                result["moving_total"] += 1
                result["moving_within"] += int(error <= allowed)
                transition = _bool(row, "reference_transition_active")
                if not transition:
                    result["moving_steady_total"] += 1
                    result["moving_steady_within"] += int(error <= allowed)
                try:
                    wind_bin = str(int(row.get("aura_wind_direction_bin_8", -1))) if active else "calm"
                except ValueError:
                    wind_bin = "unknown"
                dimensions = {
                    "vehicle": vehicle,
                    "wind_bin": wind_bin,
                    "force_level": str(row.get("aura_wind_level", "unknown")) or "unknown",
                    "disturbance_class": str(row.get("disturbance_class", "unknown")) or "unknown",
                    "command_group": str(row.get("group", "")) or scenario or "unknown",
                    "command_phase": "transition" if transition else "steady",
                }
                for dimension, label in dimensions.items():
                    bucket = result["moving_diagnostics"][dimension].setdefault(
                        label, {"rows": 0, "within": 0, "error_sum_m_s": 0.0, "max_error_m_s": 0.0},
                    )
                    bucket["rows"] += 1
                    bucket["within"] += int(error <= allowed)
                    bucket["error_sum_m_s"] += error
                    bucket["max_error_m_s"] = max(bucket["max_error_m_s"], error)
    for first, last, count in first_last_count.values():
        if count >= 2 and last > first:
            result["record_rates_hz"].append((count - 1.0) / (last - first))
    rows = max(1, int(result["rows"]))
    result["nonfinite_fraction"] = result["nonfinite"] / rows
    result["actuator_fresh_fraction"] = result["actuator_fresh"] / rows
    result["hard_saturation_fraction"] = result["hard_saturation"] / rows
    result["usable_fraction"] = result["usable"] / rows
    result["hover_within_fraction"] = result["hover_within"] / max(1, result["hover_total"])
    result["moving_within_fraction"] = result["moving_within"] / max(1, result["moving_total"])
    result["moving_steady_within_fraction"] = (
        result["moving_steady_within"] / max(1, result["moving_steady_total"])
    )
    for dimension, groups in result["moving_diagnostics"].items():
        for bucket in groups.values():
            count = int(bucket["rows"])
            bucket["within_fraction"] = bucket.pop("within") / max(1, count)
            bucket["mean_error_m_s"] = bucket.pop("error_sum_m_s") / max(1, count)
        result["moving_diagnostics"][dimension] = dict(sorted(groups.items()))
    result["record_rate_p50_hz"] = percentile(result["record_rates_hz"], 0.50)
    result["record_rate_p05_hz"] = percentile(result["record_rates_hz"], 0.05)
    result["vehicles"] = sorted(result["vehicles"])
    result["modes"] = sorted(result["modes"])
    result["wind_bins"] = sorted(v for v in result["wind_bins"] if v >= 0)
    result["force_levels"] = sorted(v for v in result["force_levels"] if v and v != "calm")
    result["mode_class_vehicles"] = {
        key: sorted(vehicles)
        for key, vehicles in sorted(result["mode_class_vehicles"].items())
    }
    result.pop("record_rates_hz", None)
    return result



def _validate_imu(path: Path) -> dict[str, Any]:
    result: dict[str, Any] = {
        "rows": 0, "nonfinite": 0, "timestamp_reverse": 0,
        "timestamp_duplicate": 0, "rates_hz": [], "vehicles": set(), "errors": [],
    }
    last_by_key: dict[tuple[str, str], int] = {}
    spans: dict[tuple[str, str], list[int]] = {}
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        headers = set(reader.fieldnames or [])
        required = {
            "source_vehicle", "scenario_id", "timestamp_sample_us",
            "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
            "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
        }
        missing = sorted(required - headers)
        if missing:
            result["errors"].append(f"missing_columns:{missing}")
            result["vehicles"] = []
            return result
        for row in reader:
            result["rows"] += 1
            vehicle = str(row.get("source_vehicle", row.get("vehicle", ""))).strip().upper()
            scenario = str(row.get("scenario_id", ""))
            result["vehicles"].add(vehicle)
            if any(not finite(row.get(key)) for key in (
                "timestamp_sample_us", "gyro_x_rad_s", "gyro_y_rad_s",
                "gyro_z_rad_s", "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
            )):
                result["nonfinite"] += 1
                continue
            ts = int(float(row["timestamp_sample_us"]))
            key = (vehicle, scenario)
            previous = last_by_key.get(key)
            if previous is not None:
                if ts < previous:
                    result["timestamp_reverse"] += 1
                    continue
                if ts == previous:
                    result["timestamp_duplicate"] += 1
                    continue
            last_by_key[key] = ts
            span = spans.setdefault(key, [ts, ts, 0])
            span[1] = ts
            span[2] += 1
    for first, last, count in spans.values():
        dt = (last - first) * 1e-6
        if count >= 2 and dt > 0:
            result["rates_hz"].append((count - 1) / dt)
    rows = max(1, result["rows"])
    result["nonfinite_fraction"] = result["nonfinite"] / rows
    result["rate_p50_hz"] = percentile(result["rates_hz"], 0.50)
    result["rate_p05_hz"] = percentile(result["rates_hz"], 0.05)
    result["vehicles"] = sorted(result["vehicles"])
    result.pop("rates_hz", None)
    return result

def validate_dataset(current_dir: Path, thresholds_path: Path, profile: str = "full") -> dict[str, Any]:
    thresholds = load_yaml(thresholds_path)["final"]
    thresholds = dict(thresholds)
    source_campaign: dict[str, Any] = {"profile": "", "errors": []}
    try:
        manifest = json.loads(
            (current_dir / "manifests/dataset_manifest.json").read_text(encoding="utf-8")
        )
        campaign_root = Path(str(manifest["campaign_root"])).expanduser().resolve()
        campaign = load_yaml(campaign_root / "campaign.yaml")
        source_campaign = {
            "campaign_id": campaign.get("campaign_id", ""),
            "campaign_root": str(campaign_root),
            "profile": campaign.get("profile", ""),
            "errors": [],
        }
    except (KeyError, OSError, TypeError, ValueError) as exc:
        source_campaign["errors"].append(str(exc))
    enforce_flight_performance = profile == "full"
    if profile == "smoke":
        # Smoke validates the acquisition pipeline, clocks, rates, two-UAV coverage,
        # wind labels, and safety telemetry. It is not a scientific dataset gate.
        thresholds["minimum_control_rows_train"] = 100
        thresholds["minimum_control_rows_validation"] = 100
        thresholds["minimum_control_rows_test"] = 100
        thresholds["minimum_wind_direction_bins_train"] = 1
        thresholds["minimum_force_levels_train"] = 1
    elif profile == "core":
        thresholds["minimum_control_rows_train"] = 2000
        thresholds["minimum_control_rows_validation"] = 500
        thresholds["minimum_control_rows_test"] = 500
        thresholds["minimum_wind_direction_bins_train"] = 4
        thresholds["minimum_force_levels_train"] = 2
    checks: list[dict[str, Any]] = []
    split_results: dict[str, Any] = {}
    imu_results: dict[str, Any] = {}
    for split in ("train", "validation", "test"):
        path = current_dir / split / "aura_control.csv.gz"
        if not path.is_file():
            split_results[split] = {"errors": ["missing_file"], "rows": 0}
        else:
            split_results[split] = _validate_split(path, split, thresholds)
        imu_path = current_dir / split / "aura_imu.csv.gz"
        if not imu_path.is_file():
            imu_results[split] = {"errors": ["missing_file"], "rows": 0}
        else:
            imu_results[split] = _validate_imu(imu_path)
    def add(check_id: str, passed: bool, evidence: Any, *, required: bool = True) -> None:
        checks.append({
            "id": check_id,
            "pass": bool(passed),
            "required": bool(required),
            "evidence": evidence,
        })
    if profile == "full":
        add(
            "SOURCE_CAMPAIGN_PROFILE_FULL",
            source_campaign.get("profile") == "full",
            source_campaign,
        )
    minimums = {
        "train": int(thresholds["minimum_control_rows_train"]),
        "validation": int(thresholds["minimum_control_rows_validation"]),
        "test": int(thresholds["minimum_control_rows_test"]),
    }
    for split, minimum in minimums.items():
        result = split_results.get(split, {})
        add(f"{split.upper()}_MIN_ROWS", int(result.get("rows", 0)) >= minimum, {"rows": result.get("rows", 0), "minimum": minimum})
        add(f"{split.upper()}_NO_VIBRATION", int(result.get("vibration_rows", 0)) == 0, result.get("vibration_rows", 0))
        add(f"{split.upper()}_FINITE", float(result.get("nonfinite_fraction", 1.0)) <= float(thresholds["nonfinite_fraction_max"]), result.get("nonfinite_fraction"))
        add(f"{split.upper()}_TIMESTAMP", int(result.get("timestamp_reverse", 1)) <= int(thresholds["timestamp_reverse_count_max"]), result.get("timestamp_reverse"))
        add(f"{split.upper()}_ACTUATOR_FRESH", float(result.get("actuator_fresh_fraction", 0.0)) >= float(thresholds["actuator_fresh_fraction_min"]), result.get("actuator_fresh_fraction"))
        add(f"{split.upper()}_NO_HARD_SATURATION", float(result.get("hard_saturation_fraction", 1.0)) <= float(thresholds["hard_saturation_fraction_max"]), result.get("hard_saturation_fraction"))
        add(f"{split.upper()}_USABLE", float(result.get("usable_fraction", 0.0)) >= float(thresholds["usable_fraction_min"]), result.get("usable_fraction"))
        add(
            f"{split.upper()}_CONTROL_RATE",
            float(result.get("record_rate_p05_hz", 0.0)) >= float(thresholds["control_record_rate_p05_hz_min"]),
            result.get("record_rate_p05_hz"),
        )
        imu = imu_results.get(split, {})
        add(f"{split.upper()}_IMU_ROWS", int(imu.get("rows", 0)) > 0, imu.get("rows", 0))
        add(f"{split.upper()}_IMU_FINITE", float(imu.get("nonfinite_fraction", 1.0)) <= float(thresholds["nonfinite_fraction_max"]), imu.get("nonfinite_fraction"))
        add(f"{split.upper()}_IMU_TIMESTAMP", int(imu.get("timestamp_reverse", 1)) <= int(thresholds["timestamp_reverse_count_max"]), imu.get("timestamp_reverse"))
        add(
            f"{split.upper()}_IMU_RATE",
            float(imu.get("rate_p05_hz", 0.0)) >= float(thresholds["imu_rate_p05_hz_min"]),
            imu.get("rate_p05_hz"),
        )
    train = split_results.get("train", {})
    add("TRAIN_BOTH_UAV", set(thresholds["required_source_vehicles"]).issubset(set(train.get("vehicles", []))), train.get("vehicles", []))
    add("TRAIN_BOTH_MODES", set(thresholds["required_modes_train"]).issubset(set(train.get("modes", []))), train.get("modes", []))
    add("TRAIN_WIND_DIRECTIONS", len(train.get("wind_bins", [])) >= int(thresholds["minimum_wind_direction_bins_train"]), train.get("wind_bins", []))
    add("TRAIN_FORCE_LEVELS", len(train.get("force_levels", [])) >= int(thresholds["minimum_force_levels_train"]), train.get("force_levels", []))
    for split, result in split_results.items():
        if split in {"validation", "test"}:
            required_vehicles = set(thresholds["required_source_vehicles"])
            coverage = result.get("mode_class_vehicles", {})
            incomplete = {
                key: vehicles
                for key, vehicles in coverage.items()
                if str(key).split(":", 1)[-1] != "calm"
                and not required_vehicles.issubset(set(vehicles))
            }
            add(
                f"{split.upper()}_MODE_CLASS_BOTH_UAV",
                bool(coverage) and not incomplete,
                {"coverage": coverage, "incomplete": incomplete},
                required=enforce_flight_performance,
            )
        if result.get("hover_total", 0):
            add(
                f"{split.upper()}_HOVER_ERROR",
                float(result.get("hover_within_fraction", 0.0)) >= float(thresholds["hover_position_error"]["required_fraction_within"]),
                result.get("hover_within_fraction"),
                required=enforce_flight_performance,
            )
        if result.get("moving_total", 0):
            add(
                f"{split.upper()}_MOVING_ERROR",
                float(result.get("moving_steady_within_fraction", 0.0)) >= float(thresholds["moving_velocity_error"]["required_fraction_within"]),
                {
                    "steady": result.get("moving_steady_within_fraction"),
                    "all": result.get("moving_within_fraction"),
                    "steady_rows": result.get("moving_steady_total"),
                    "transition_rows": result.get("moving_total", 0) - result.get("moving_steady_total", 0),
                },
                required=enforce_flight_performance,
            )
    failed_required = [check for check in checks if check["required"] and not check["pass"]]
    passed = not failed_required
    pass_status = {
        "smoke": "AURA_SMOKE_PASS",
        "core": "AURA_CORE_PASS",
        "full": "AURA_DATASET_PASS",
    }[profile]
    fail_status = {
        "smoke": "AURA_SMOKE_FAIL",
        "core": "AURA_CORE_FAIL",
        "full": "AURA_DATASET_FAIL",
    }[profile]
    report = {
        "pass": passed,
        "status": pass_status if passed else fail_status,
        "profile": profile,
        "source_campaign": source_campaign,
        "failed_required_checks": failed_required,
        "splits": split_results,
        "imu": imu_results,
        "checks": checks,
    }
    reports_dir = current_dir / "reports"
    reports_dir.mkdir(parents=True, exist_ok=True)
    write_json(reports_dir / "data_quality_report.json", report)
    lines = ["# AURA Data Quality Report", "", f"**Status:** `{report['status']}`", "", "## Checks", ""]
    for check in checks:
        if check["pass"]:
            mark = "PASS"
        elif check["required"]:
            mark = "FAIL"
        else:
            mark = "WARN"
        requirement = "required" if check["required"] else "diagnostic"
        lines.append(f"- **{mark}** `{check['id']}` ({requirement}) — `{check['evidence']}`")
    lines += ["", "## Split statistics", ""]
    for split, result in split_results.items():
        lines.append(f"### {split}")
        lines.append("")
        for key in ("rows", "vehicles", "modes", "wind_bins", "force_levels", "nonfinite_fraction", "timestamp_reverse", "timestamp_duplicate", "actuator_fresh_fraction", "hard_saturation_fraction", "usable_fraction", "hover_within_fraction", "moving_within_fraction", "moving_steady_within_fraction", "record_rate_p50_hz", "record_rate_p05_hz"):
            if key in result:
                lines.append(f"- `{key}`: `{result[key]}`")
        lines.append("")
    lines += ["## Moving diagnostics", ""]
    for split, result in split_results.items():
        for dimension, groups in result.get("moving_diagnostics", {}).items():
            if not groups:
                continue
            lines += [f"### {split} / {dimension}", "", "| group | rows | within | mean error | max error |", "|---|---:|---:|---:|---:|"]
            ranked = sorted(groups.items(), key=lambda item: (item[1]["within_fraction"], -item[1]["rows"], item[0]))
            for name, stats in ranked[:10]:
                lines.append(
                    f"| {name} | {stats['rows']} | {stats['within_fraction']:.4f} | "
                    f"{stats['mean_error_m_s']:.4f} | {stats['max_error_m_s']:.4f} |"
                )
            lines.append("")
    lines += ["## IMU statistics", ""]
    for split, result in imu_results.items():
        lines.append(f"### {split}")
        lines.append("")
        for key in ("rows", "vehicles", "nonfinite_fraction", "timestamp_reverse", "timestamp_duplicate", "rate_p50_hz", "rate_p05_hz"):
            if key in result:
                lines.append(f"- `{key}`: `{result[key]}`")
        lines.append("")
    (reports_dir / "data_quality_report.md").write_text("\n".join(lines), encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--current", default="/home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA/data/current")
    parser.add_argument("--thresholds", default=str(package_share() / "config/quality_thresholds.yaml"))
    parser.add_argument("--profile", choices=["smoke", "core", "full"], default="full")
    args = parser.parse_args()
    report = validate_dataset(Path(args.current).expanduser().resolve(), Path(args.thresholds).expanduser().resolve(), profile=args.profile)
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report["pass"] else 2)


if __name__ == "__main__":
    main()
