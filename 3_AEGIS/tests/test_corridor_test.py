import csv
import math

import pytest
import yaml

from aegis.corridor_test import _metrics, analyze, generate_scenario


def test_corridor_metrics_require_clearance_and_progress():
    rows = [
        {
            "phase": "evaluate",
            "x_m": str(-index),
            "y_m": "0.02",
            "vx_ref_ned_m_s": "0.65",
            "vy_ref_ned_m_s": "0.0",
            "vx_m_s": "0.6",
            "vy_m_s": "0.0",
            "vehicle_local_position_setpoint_accel_body_x_m_s2": "0.1",
            "vehicle_local_position_setpoint_accel_body_y_m_s2": "0.1",
            "allocator_hard_saturation": "0",
        }
        for index in range(10)
    ]

    metrics = _metrics(rows)

    assert metrics["pass"] is True
    assert metrics["wall_touched"] is False
    assert metrics["longitudinal_progress_m"] == 9.0


def test_corridor_requires_twenty_percent_lateral_velocity_improvement(tmp_path):
    fieldnames = (
        "phase", "x_m", "y_m", "vx_ref_ned_m_s", "vy_ref_ned_m_s",
        "vx_m_s", "vy_m_s",
        "vehicle_local_position_setpoint_accel_body_x_m_s2",
        "vehicle_local_position_setpoint_accel_body_y_m_s2",
        "allocator_hard_saturation",
    )

    def write_case(name, cross_error):
        root = tmp_path / name
        root.mkdir()
        with (root / "validation_A_control.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames)
            writer.writeheader()
            for index in range(30):
                writer.writerow({
                    "phase": "evaluate", "x_m": -index, "y_m": 0.02,
                    "vx_ref_ned_m_s": 0.65, "vy_ref_ned_m_s": 0.0,
                    "vx_m_s": 0.60,
                    "vy_m_s": 0.0 if index < 20 else cross_error,
                    "vehicle_local_position_setpoint_accel_body_x_m_s2": 0.1,
                    "vehicle_local_position_setpoint_accel_body_y_m_s2": 0.1,
                    "allocator_hard_saturation": 0,
                })
        return root

    report = analyze(
        write_case("baseline", 0.10),
        write_case("pipeline", 0.07),
        tmp_path / "report.json",
    )

    assert report["status"] == "AEGIS_MOVING_CORRIDOR_PASS"
    assert report["pipeline_improvement"][
        "lateral_velocity_percent"
    ] == pytest.approx(30.0)


def test_corridor_rejects_uncentered_initial_state():
    rows = [
        {
            "phase": "evaluate", "x_m": str(-index), "y_m": "0.1",
            "vx_ref_ned_m_s": "0.65", "vy_ref_ned_m_s": "0.0",
            "vx_m_s": "0.6", "vy_m_s": "0.0",
            "vehicle_local_position_setpoint_accel_body_x_m_s2": "0.1",
            "vehicle_local_position_setpoint_accel_body_y_m_s2": "0.1",
            "allocator_hard_saturation": "0",
        }
        for index in range(10)
    ]

    assert _metrics(rows)["pass"] is False


def test_corridor_checks_initial_state_immediately_before_wind():
    rows = [
        {
            "phase": "evaluate", "phase_time_s": index * 0.1,
            "force_magnitude_n": 1.0 if index >= 20 else 0.0,
            "x_m": str(-index), "y_m": "0.1" if index < 10 else "0.01",
            "vx_ref_ned_m_s": "0.65", "vy_ref_ned_m_s": "0.0",
            "vx_m_s": "0.6", "vy_m_s": "0.0",
            "vehicle_local_position_setpoint_accel_body_x_m_s2": "0.1",
            "vehicle_local_position_setpoint_accel_body_y_m_s2": "0.1",
            "allocator_hard_saturation": "0",
        }
        for index in range(30)
    ]

    assert _metrics(rows)["pass"] is True


def test_along_axis_scenario_and_acceptance(tmp_path):
    template = tmp_path / "template.yaml"
    template.write_text(
        "scenarios:\n- aura_mode: MOVING\n  assignment: A\n",
        encoding="utf-8",
    )
    scenario = tmp_path / "scenario.yaml"
    generate_scenario(template, scenario, seed=1, axis="along")
    document = yaml.safe_load(scenario.read_text(encoding="utf-8"))
    assert document["scenarios"][0]["yaw_ned_rad"] == pytest.approx(
        math.pi / 2.0,
    )
    assert all(
        event["force_n"][0] == 0.0
        for event in document["scenarios"][0]["disturbance"]["events"]
    )
    for axis, force_y in (("headwind", 2.0), ("tailwind", -2.0)):
        generate_scenario(template, scenario, seed=1, axis=axis)
        event = yaml.safe_load(scenario.read_text(encoding="utf-8"))[
            "scenarios"
        ][0]["disturbance"]["events"][0]
        assert event["force_n"] == [0.0, force_y, 0.0]
        assert event["disturbance_class"] == "wind_steady"
        assert event["event_duration_seconds"] == 15.5

    fieldnames = (
        "phase", "x_m", "y_m", "vx_ref_ned_m_s", "vy_ref_ned_m_s",
        "vx_m_s", "vy_m_s",
        "vehicle_local_position_setpoint_accel_body_x_m_s2",
        "vehicle_local_position_setpoint_accel_body_y_m_s2",
        "allocator_hard_saturation",
    )

    def write_case(name, along_error):
        root = tmp_path / name
        root.mkdir()
        with (root / "validation_A_control.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames)
            writer.writeheader()
            for index in range(30):
                writer.writerow({
                    "phase": "evaluate", "x_m": -index, "y_m": 0.02,
                    "vx_ref_ned_m_s": -0.65, "vy_ref_ned_m_s": 0.0,
                    "vx_m_s": -0.65 + along_error, "vy_m_s": 0.01,
                    "vehicle_local_position_setpoint_accel_body_x_m_s2": 0.1,
                    "vehicle_local_position_setpoint_accel_body_y_m_s2": 0.1,
                    "allocator_hard_saturation": 0,
                })
        return root

    report = analyze(
        write_case("baseline", 0.10),
        write_case("pipeline", 0.08),
        tmp_path / "report.json",
        axis="along",
    )
    assert report["status"] == "AEGIS_MOVING_ALONG_WIND_PASS"

    report = analyze(
        tmp_path / "baseline",
        tmp_path / "pipeline",
        tmp_path / "headwind_report.json",
        axis="headwind",
    )
    assert report["status"] == "AEGIS_MOVING_HEADWIND_PASS"
    assert report["baseline"]["pass"] is True
    assert report["pipeline"]["pass"] is True
