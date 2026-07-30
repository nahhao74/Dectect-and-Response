import csv

from aegis.live_response_plot import load_vehicle_series


def test_live_plot_reads_latest_scenario_in_body_flu(tmp_path):
    path = tmp_path / "validation_A_control.csv"
    fields = (
        "scenario_id", "phase", "record_time_s",
        "injected_force_body_x_n", "injected_force_body_y_n",
        "vx_ref_body_flu_m_s", "vx_meas_body_flu_m_s",
        "vy_ref_body_flu_m_s", "vy_meas_body_flu_m_s",
        "velocity_error_body_x_m_s", "velocity_error_body_y_m_s",
        "vehicle_local_position_setpoint_accel_body_x_m_s2",
        "vehicle_local_position_setpoint_accel_body_y_m_s2",
        "force_magnitude_n", "disturbance_class",
    )
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for scenario, time in (("RXY001", 1.0), ("RXY002", 2.0), ("RXY002", 2.5)):
            writer.writerow({
                "scenario_id": scenario, "phase": "evaluate",
                "record_time_s": time, "injected_force_body_x_n": 1.2,
                "injected_force_body_y_n": -0.4,
                "vx_ref_body_flu_m_s": 0.65,
                "vx_meas_body_flu_m_s": 0.5,
                "vy_ref_body_flu_m_s": 0.0,
                "vy_meas_body_flu_m_s": -0.1,
                "velocity_error_body_x_m_s": 0.15,
                "velocity_error_body_y_m_s": 0.1,
                "vehicle_local_position_setpoint_accel_body_x_m_s2": 0.3,
                "vehicle_local_position_setpoint_accel_body_y_m_s2": -0.2,
                "force_magnitude_n": 1.2,
                "disturbance_class": "wind_gust",
            })

    data = load_vehicle_series(tmp_path, "A")

    assert data is not None
    assert data["scenario"] == "RXY002"
    assert data["time"] == [0.0, 0.5]
    assert data["force_x"] == [1.2, 1.2]
    assert data["vy_meas"] == [-0.1, -0.1]
    assert data["error_x"] == [0.15, 0.15]
    assert data["acceleration_setpoint_y"] == [-0.2, -0.2]
    assert data["motion"] == "vx"
    assert data["wind_class"] == "wind_gust"
    assert load_vehicle_series(tmp_path, "A", "RXY001")["scenario"] == "RXY001"
