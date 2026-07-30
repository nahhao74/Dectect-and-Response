import math

import pytest

from aegis.comparison_visualizer import (
    _disturbance_active,
    _force_level_label,
    _motion_axes,
    _paired_scenarios,
    _reference,
    _summary,
    _transient_summary,
    _velocity_transient,
    ned_to_enu,
)


def test_force_level_label_is_stable_for_sampled_peak():
    assert _force_level_label(14.9999997) == "15N"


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


def test_velocity_transient_reports_peak_iae_overshoot_and_settling() -> None:
    rows = [
        {
            "phase": "evaluate", "record_time_s": str(index * 0.1),
            "force_magnitude_n": "1" if index < 3 else "0",
            "injected_force_body_x_n": "1",
            "injected_force_body_y_n": "0",
            "velocity_error_body_x_m_s": str(value),
            "velocity_error_body_y_m_s": "0",
            "vehicle_local_position_setpoint_accel_body_x_m_s2": str(index % 2),
            "vehicle_local_position_setpoint_accel_body_y_m_s2": "0",
        }
        for index, value in enumerate((-0.2, -0.4, -0.2, 0.15, 0.05, 0.04, 0.03, 0.02))
    ]

    metrics = _velocity_transient(rows)

    assert metrics["peak_error_m_s"] == pytest.approx(0.4)
    assert metrics["iae_m"] == pytest.approx(0.06)
    assert metrics["overshoot_m_s"] == pytest.approx(0.15)
    assert metrics["settling_time_s"] == pytest.approx(0.2)
    assert metrics["acceleration_jitter_rms_m_s2"] == pytest.approx(1.0)


def test_transient_summary_compares_only_paired_values() -> None:
    def transient(settling: float | None) -> dict[str, float | None]:
        return {
            "peak_error_m_s": 1.0,
            "iae_m": 1.0,
            "overshoot_m_s": 1.0,
            "settling_time_s": settling,
            "acceleration_jitter_rms_m_s2": 1.0,
        }

    result = _transient_summary([
        {
            "baseline_transient": transient(4.0),
            "pipeline_transient": transient(5.0),
        },
        {
            "baseline_transient": transient(None),
            "pipeline_transient": transient(2.0),
        },
    ])

    assert result["settling_time_s"] == {
        "baseline_mean": 4.0,
        "pipeline_mean": 5.0,
        "wins": 0,
        "paired_scenarios": 1,
    }
