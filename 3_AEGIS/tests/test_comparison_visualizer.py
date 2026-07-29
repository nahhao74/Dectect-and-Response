import math

import pytest

from aegis.comparison_visualizer import (
    _disturbance_active,
    _motion_axes,
    _paired_scenarios,
    _reference,
    _summary,
    ned_to_enu,
)


def test_visualizer_converts_ned_and_integrates_reference() -> None:
    rows = [
        {
            "phase": "evaluate", "record_time_s": "0.0",
            "x_m": "1", "y_m": "2", "z_m": "-3",
            "vx_ref_ned_m_s": "1", "vy_ref_ned_m_s": "-2",
        },
        {
            "phase": "evaluate", "record_time_s": "0.1",
            "x_m": "1", "y_m": "2", "z_m": "-3",
            "vx_ref_ned_m_s": "1", "vy_ref_ned_m_s": "-2",
        },
    ]

    assert ned_to_enu(1.0, 2.0, -3.0) == (2.0, 1.0, 3.0)
    assert _reference(rows) == [(2.0, 1.0, 3.0), (1.8, 1.1, 3.0)]


def test_summary_reports_sample_weighted_improvement() -> None:
    result = _summary([
        {"samples": 100, "baseline_rms": 1.0, "pipeline_rms": 0.5},
        {"samples": 100, "baseline_rms": 1.0, "pipeline_rms": 1.0},
    ])

    assert result["baseline_rms"] == pytest.approx(1.0)
    assert result["pipeline_rms"] == pytest.approx(math.sqrt(0.625))
    assert result["improvement_percent"] == pytest.approx(20.9430585)
    assert result["wins"] == 1


def test_motion_axes_uses_body_reference_components() -> None:
    assert _motion_axes([{
        "vx_ref_body_flu_m_s": "0.5", "vy_ref_body_flu_m_s": "0.0",
    }]) == "vx"
    assert _motion_axes([{
        "vx_ref_body_flu_m_s": "0.0", "vy_ref_body_flu_m_s": "-0.5",
    }]) == "vy"
    assert _motion_axes([{
        "vx_ref_body_flu_m_s": "0.5", "vy_ref_body_flu_m_s": "-0.5",
    }]) == "vx_vy"


def test_comparison_rejects_different_scenario_sets() -> None:
    with pytest.raises(ValueError, match="scenario sets differ"):
        _paired_scenarios({"RXY001": []}, {"RXY002": []})


def test_disturbance_active_excludes_zero_force_rows() -> None:
    active = {"phase": "evaluate", "force_magnitude_n": "1.2"}
    assert _disturbance_active([
        {"phase": "evaluate", "force_magnitude_n": "0.0"},
        active,
        {"phase": "recovery", "force_magnitude_n": "1.2"},
    ]) == [active]
