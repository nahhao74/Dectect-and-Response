import csv
import gzip
import json
from pathlib import Path

from aura_data_acquisition.dataset_validate import _validate_split, validate_dataset


CONTROL_COLUMNS = [
    "record_time_s", "vx_ref_body_flu_m_s", "vy_ref_body_flu_m_s",
    "vx_meas_body_flu_m_s", "vy_meas_body_flu_m_s", "x_m", "y_m",
    "roll_rad", "pitch_rad", "yaw_rad", "measured_accel_body_x_m_s2",
    "measured_accel_body_y_m_s2", "injected_force_body_x_n",
    "injected_force_body_y_n", "motor_headroom_min", "source_vehicle",
    "vehicle_attitude_setpoint_roll_rad",
    "vehicle_attitude_setpoint_pitch_rad",
    "vehicle_local_position_setpoint_accel_body_x_m_s2",
    "vehicle_local_position_setpoint_accel_body_y_m_s2",
    "motor_command_0", "motor_command_1", "motor_command_2", "motor_command_3",
    "scenario_id", "aura_mode", "aura_wind_active_label",
    "aura_wind_direction_bin_8", "aura_wind_level", "aura_usable",
    "actuator_telemetry_fresh", "allocator_hard_saturation",
    "position_hold_error_horizontal_m", "velocity_error_body_x_m_s",
    "velocity_error_body_y_m_s", "force_magnitude_n", "disturbance_class",
    "reference_transition_active",
]

IMU_COLUMNS = [
    "source_vehicle", "scenario_id", "timestamp_sample_us",
    "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
    "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
]


def _write_control(path: Path, split: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(path, "wt", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=CONTROL_COLUMNS)
        writer.writeheader()
        for i in range(140):
            vehicle = "A" if i % 2 == 0 else "B"
            mode = "HOVER" if split != "train" or i < 70 else "MOVING"
            t = (i // 2) * 0.02
            # Deliberately repeat one cached timestamp per vehicle. This is not reversal.
            if i in {20, 21}:
                t = 0.18
            writer.writerow({
                "record_time_s": t,
                "vx_ref_body_flu_m_s": 0.0,
                "vy_ref_body_flu_m_s": 0.0,
                "vx_meas_body_flu_m_s": 0.0,
                "vy_meas_body_flu_m_s": 0.0,
                "x_m": 0.0,
                "y_m": 0.0,
                "roll_rad": 0.0,
                "pitch_rad": 0.0,
                "yaw_rad": 0.0,
                "measured_accel_body_x_m_s2": 0.0,
                "measured_accel_body_y_m_s2": 0.0,
                "injected_force_body_x_n": 1.5,
                "injected_force_body_y_n": 0.0,
                "motor_headroom_min": 0.5,
                "vehicle_attitude_setpoint_roll_rad": 0.0,
                "vehicle_attitude_setpoint_pitch_rad": 0.0,
                "vehicle_local_position_setpoint_accel_body_x_m_s2": 0.0,
                "vehicle_local_position_setpoint_accel_body_y_m_s2": 0.0,
                "motor_command_0": 0.4,
                "motor_command_1": 0.4,
                "motor_command_2": 0.4,
                "motor_command_3": 0.4,
                "source_vehicle": vehicle,
                "scenario_id": f"{split}_{vehicle}",
                "aura_mode": mode,
                "aura_wind_active_label": 1,
                "aura_wind_direction_bin_8": 0,
                "aura_wind_level": "medium",
                "aura_usable": 1,
                "actuator_telemetry_fresh": 1,
                "allocator_hard_saturation": 0,
                # Intentionally outside the full flight-performance bound.
                "position_hold_error_horizontal_m": 99.0,
                "velocity_error_body_x_m_s": 0.0 if mode == "MOVING" and vehicle == "A" else 99.0,
                "velocity_error_body_y_m_s": 0.0,
                "force_magnitude_n": 1.5,
                "disturbance_class": "wind_steady",
                "reference_transition_active": int(mode == "MOVING" and vehicle == "B"),
            })


def _write_imu(path: Path, split: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(path, "wt", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=IMU_COLUMNS)
        writer.writeheader()
        for vehicle in ("A", "B"):
            for i in range(220):
                ts = i * 5000
                if i == 100:
                    ts = 99 * 5000  # duplicate cached sample
                writer.writerow({
                    "source_vehicle": vehicle,
                    "scenario_id": f"{split}_{vehicle}",
                    "timestamp_sample_us": ts,
                    "gyro_x_rad_s": 0.0,
                    "gyro_y_rad_s": 0.0,
                    "gyro_z_rad_s": 0.0,
                    "accel_x_m_s2": 0.0,
                    "accel_y_m_s2": 0.0,
                    "accel_z_m_s2": 9.81,
                })


def test_control_duplicate_is_not_reverse(tmp_path: Path):
    path = tmp_path / "control.csv.gz"
    _write_control(path, "train")
    thresholds = {
        "hover_position_error": {"base_m": 0.35, "per_force_n_m": 0.25, "maximum_m": 1.6},
        "moving_velocity_error": {"base_m_s": 0.4, "per_force_n_m_s": 0.18, "maximum_m_s": 1.2},
    }
    result = _validate_split(path, "train", thresholds)
    assert result["timestamp_reverse"] == 0
    assert result["timestamp_duplicate"] > 0


def test_moving_diagnostics_identify_worst_vehicle(tmp_path: Path):
    path = tmp_path / "control.csv.gz"
    _write_control(path, "train")
    thresholds = {
        "hover_position_error": {"base_m": 0.35, "per_force_n_m": 0.25, "maximum_m": 1.6},
        "moving_velocity_error": {"base_m_s": 0.4, "per_force_n_m_s": 0.18, "maximum_m_s": 1.2},
    }

    result = _validate_split(path, "train", thresholds)
    vehicles = result["moving_diagnostics"]["vehicle"]

    assert vehicles["A"]["within_fraction"] == 1.0
    assert vehicles["B"]["within_fraction"] == 0.0
    assert vehicles["B"]["mean_error_m_s"] > vehicles["A"]["mean_error_m_s"]

    assert result["moving_within_fraction"] < 0.95
    assert result["moving_steady_within_fraction"] == 1.0


def test_smoke_uses_integrity_gates_not_full_performance_gate(tmp_path: Path):
    current = tmp_path / "current"
    for split in ("train", "validation", "test"):
        _write_control(current / split / "aura_control.csv.gz", split)
        _write_imu(current / split / "aura_imu.csv.gz", split)
    thresholds = Path(__file__).resolve().parents[1] / "config" / "quality_thresholds.yaml"
    report = validate_dataset(current, thresholds, profile="smoke")
    assert report["pass"] is True
    assert report["status"] == "AURA_SMOKE_PASS"
    warnings = {c["id"] for c in report["checks"] if not c["pass"] and not c["required"]}
    assert "TRAIN_HOVER_ERROR" in warnings


def test_full_validation_rejects_core_campaign(tmp_path: Path):
    current = tmp_path / "current"
    for split in ("train", "validation", "test"):
        _write_control(current / split / "aura_control.csv.gz", split)
        _write_imu(current / split / "aura_imu.csv.gz", split)
    campaign = tmp_path / "campaign"
    campaign.mkdir()
    (campaign / "campaign.yaml").write_text(
        "campaign_id: core_test\nprofile: core\n", encoding="utf-8",
    )
    manifests = current / "manifests"
    manifests.mkdir()
    (manifests / "dataset_manifest.json").write_text(
        json.dumps({"campaign_root": str(campaign)}), encoding="utf-8",
    )
    thresholds = Path(__file__).resolve().parents[1] / "config" / "quality_thresholds.yaml"

    report = validate_dataset(current, thresholds, profile="full")

    check = next(c for c in report["checks"] if c["id"] == "SOURCE_CAMPAIGN_PROFILE_FULL")
    assert check["pass"] is False
    assert check["evidence"]["profile"] == "core"
