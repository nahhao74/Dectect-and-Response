import csv
import json

from aegis.response_plot import write_plot


def test_response_plot_contains_force_and_paired_velocity_error(tmp_path):
    roots = [tmp_path / name for name in ("baseline", "pipeline")]
    fields = (
        "scenario_id", "phase", "phase_time_s", "force_magnitude_n",
        "velocity_error_body_x_m_s", "velocity_error_body_y_m_s",
    )
    for root, error in zip(roots, (0.2, 0.1)):
        root.mkdir()
        with (root / "validation_A_control.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerow({
                "scenario_id": "RXY001", "phase": "evaluate",
                "phase_time_s": 1.0, "force_magnitude_n": 1.5,
                "velocity_error_body_x_m_s": error,
                "velocity_error_body_y_m_s": 0.0,
            })
    report = tmp_path / "report.json"
    report.write_text(json.dumps({"modes": {"MOVING": {"scenarios": [{
        "scenario_id": "RXY001", "vehicle": "A",
        "improvement_percent": 50.0,
    }]}}}))
    output = tmp_path / "response.html"

    assert write_plot(roots[0], roots[1], report, output) == ("RXY001", "A")
    content = output.read_text()
    assert "Applied wind force" in content
    assert "Horizontal velocity-error response" in content
    assert '"force":[1.5]' in content
    assert '"error":[0.1]' in content
