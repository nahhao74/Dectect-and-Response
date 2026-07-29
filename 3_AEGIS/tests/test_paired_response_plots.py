import csv
import json

from aegis.paired_response_plots import write_paired_plots


def test_paired_response_plots_writes_one_png_per_scenario(tmp_path):
    fields = (
        "scenario_id", "phase", "record_time_s", "disturbance_class",
        "force_magnitude_n", "injected_force_body_x_n",
        "injected_force_body_y_n", "vx_ref_body_flu_m_s",
        "vy_ref_body_flu_m_s", "vx_meas_body_flu_m_s",
        "vy_meas_body_flu_m_s", "velocity_error_body_x_m_s",
        "velocity_error_body_y_m_s",
    )
    roots = []
    for name, error in (("baseline", 0.2), ("pipeline", 0.1)):
        root = tmp_path / name
        root.mkdir()
        roots.append(root)
        with (root / "validation_A_control.csv").open(
            "w", newline="", encoding="utf-8",
        ) as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerow({
                "scenario_id": "RXY001", "phase": "evaluate",
                "record_time_s": 1.0, "disturbance_class": "wind_gust",
                "force_magnitude_n": 1.2,
                "injected_force_body_x_n": 1.2,
                "injected_force_body_y_n": 0.0,
                "vx_ref_body_flu_m_s": 0.65,
                "vy_ref_body_flu_m_s": 0.0,
                "vx_meas_body_flu_m_s": 0.5,
                "vy_meas_body_flu_m_s": 0.0,
                "velocity_error_body_x_m_s": error,
                "velocity_error_body_y_m_s": 0.0,
            })
    report = tmp_path / "report.json"
    report.write_text(json.dumps({"modes": {"MOVING": {
        "scenarios": [{
            "scenario_id": "RXY001", "vehicle": "A",
            "improvement_percent": 50.0,
        }],
        "active_scenarios": [{
            "scenario_id": "RXY001", "vehicle": "A",
            "improvement_percent": 50.0,
        }],
    }}}), encoding="utf-8")

    outputs = write_paired_plots(
        roots[0], roots[1], report, tmp_path / "plots", "duration=2.2",
    )

    assert outputs == [tmp_path / "plots/RXY001_uav_a.png"]
    assert outputs[0].stat().st_size > 1000
