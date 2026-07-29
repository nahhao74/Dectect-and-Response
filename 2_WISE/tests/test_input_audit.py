import csv
import gzip
from pathlib import Path

from wise.input_audit import REQUIRED_COLUMNS, audit_split


def test_hover_input_audit_accepts_finite_100_hz_data(tmp_path: Path):
    path = tmp_path / "aura_control.csv.gz"
    fieldnames = sorted(REQUIRED_COLUMNS)
    with gzip.open(path, "wt", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for index in range(101):
            row = {name: "0" for name in fieldnames}
            row.update({
                "record_time_s": str(index * 0.01),
                "source_vehicle": "A",
                "flight_id": "flight",
                "scenario_id": "hover",
                "aura_mode": "HOVER",
                "aura_usable": "1",
                "position_v_xy_valid": "1",
                "actuator_telemetry_fresh": "1",
            })
            writer.writerow(row)

    result = audit_split(path)

    assert result["pass"]
    assert result["control_rate_median_hz"] == 100.0
