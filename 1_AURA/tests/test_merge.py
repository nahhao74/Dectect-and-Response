import csv
from pathlib import Path

from aura_data_acquisition.dataset_merge import _derive


def test_derive_hover_wind():
    row = {
        "control_mode": "position_hold",
        "injected_force_body_x_n": "1.0",
        "injected_force_body_y_n": "0.0",
        "disturbance_envelope_gain": "1",
        "allocator_hard_saturation": "0",
        "actuator_telemetry_fresh": "1",
        "phase": "evaluate",
    }
    out = _derive(row, "03_hover_wind", "train")
    assert out["aura_mode"] == "HOVER"
    assert out["aura_wind_active_label"] == "1"
    assert out["aura_wind_direction_bin_8"] == "0"
    assert out["aura_usable"] == "1"

    row["injected_force_body_x_n"] = "0.02"
    below_detection_floor = _derive(row, "03_hover_wind", "train")
    assert below_detection_floor["aura_wind_active_label"] == "0"
    assert below_detection_floor["aura_wind_level"] == "calm"
