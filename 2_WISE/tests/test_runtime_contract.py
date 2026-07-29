import math
from types import SimpleNamespace

import pytest
from px4_msgs.msg import VehicleStatus

from wise.runtime_node import (
    _aura_context,
    _observer_disagreement,
    _quaternion_to_rpy,
    _vehicle_is_armed,
)
from wise.shadow_validate import _estimate_metrics, _percentile
from wise.soak_benchmark import _summarize
from wise.acceptance import _provisional_observer


def test_runtime_quaternion_contract_is_ned_frd_rpy():
    yaw = math.pi / 2.0
    roll, pitch, measured_yaw = _quaternion_to_rpy(
        [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)],
    )

    assert roll == pytest.approx(0.0)
    assert pitch == pytest.approx(0.0)
    assert measured_yaw == pytest.approx(yaw)


def test_runtime_uses_available_vehicle_status_as_arming_gate():
    assert _vehicle_is_armed(
        SimpleNamespace(arming_state=VehicleStatus.ARMING_STATE_ARMED),
    )
    assert not _vehicle_is_armed(
        SimpleNamespace(arming_state=VehicleStatus.ARMING_STATE_DISARMED),
    )


def test_runtime_reports_observer_disagreement():
    hgdo = SimpleNamespace(disturbance_xy_m_s2=(1.0, 2.0))
    uio = SimpleNamespace(disturbance_xy_m_s2=(4.0, 6.0))

    assert _observer_disagreement(hgdo, uio) == pytest.approx(5.0)


def test_runtime_reads_aura_moving_gate():
    message = SimpleNamespace(status=[SimpleNamespace(values=[
        SimpleNamespace(key="mode", value="MOVING"),
        SimpleNamespace(key="wind_active", value="True"),
        SimpleNamespace(key="valid", value="True"),
    ])])

    assert _aura_context(message) == ("MOVING", True, True)


def test_shadow_validation_percentile_uses_observed_sample():
    assert _percentile([4.0, 1.0, 3.0, 2.0], 0.95) == 3.0


def test_shadow_validation_rate_ignores_samples_outside_campaign():
    rows = [
        {
            "wall_time_s": str(timestamp),
            "force_enu_x_n": "0.0",
            "force_enu_y_n": "0.5",
            "scenario_id": "event",
        }
        for timestamp in (1.0, 1.01, 1.02)
    ]

    metrics = _estimate_metrics(
        [(1.0, 0.2, 0.0), (1.01, 0.2, 0.0), (1.02, 0.2, 0.0), (100.0, 0.0, 0.0)],
        ([1.0, 1.01, 1.02], rows),
    )

    assert metrics["aligned_messages"] == 3
    assert metrics["effective_rate_hz"] == pytest.approx(100.0)


def test_shadow_validation_rate_ignores_inactive_mode_gap():
    times = [1.0, 1.01, 10.0, 10.01]
    rows = [
        {
            "wall_time_s": str(timestamp),
            "force_enu_x_n": "0.0",
            "force_enu_y_n": "0.5",
            "scenario_id": "event",
        }
        for timestamp in times
    ]

    metrics = _estimate_metrics(
        [(timestamp, 0.2, 0.0) for timestamp in times],
        (times, rows),
    )

    assert metrics["effective_rate_hz"] == pytest.approx(100.0)


def test_shadow_validation_separates_settled_error_from_onset():
    times = [1.0 + 0.01 * index for index in range(40)]
    rows = [
        {
            "wall_time_s": str(timestamp),
            "force_enu_x_n": "0.0",
            "force_enu_y_n": "2.3",
            "scenario_id": "steady",
            "disturbance_class": "wind_steady",
        }
        for timestamp in times
    ]
    samples = [
        (timestamp, 0.0 if index < 25 else 1.0, 0.0)
        for index, timestamp in enumerate(times)
    ]

    metrics = _estimate_metrics(samples, (times, rows))

    assert metrics["active_vector_rmse_m_s2"] > 0.0
    assert metrics["settled_active_vector_rmse_m_s2"] == pytest.approx(0.0)


def test_shadow_validation_reports_class_scale_and_event_drift():
    times = [1.0 + 0.01 * index for index in range(4)]
    rows = [
        {
            "wall_time_s": str(timestamp),
            "force_enu_x_n": "0.0",
            "force_enu_y_n": "2.3",
            "scenario_id": "steady",
            "disturbance_class": "wind_steady",
        }
        for timestamp in times
    ]
    samples = [
        (timestamp, estimate, 0.0)
        for timestamp, estimate in zip(times, (1.0, 1.0, 0.5, 0.5))
    ]

    metrics = _estimate_metrics(samples, (times, rows))

    assert metrics[
        "diagnostic_optimal_output_scale_by_class"
    ]["wind_steady"] == pytest.approx(1.2)
    assert metrics[
        "diagnostic_second_half_gain_ratio_by_class"
    ]["wind_steady"] == pytest.approx(0.5)


def test_soak_summary_preserves_worst_case_deadline():
    metrics = _summarize([0.1, 0.2, 10.0])

    assert metrics["worst_ms"] == 10.0
    assert metrics["deadline_misses_10ms"] == 1


def test_hover_provisionally_prefers_faster_hgdo_at_equivalent_accuracy():
    hgdo = {
        "event_recall": 1.0,
        "latency_median_ms": 195.0,
        "active_vector_rmse_m_s2": 0.219,
    }
    uio = {
        "event_recall": 1.0,
        "latency_median_ms": 220.0,
        "active_vector_rmse_m_s2": 0.218,
    }

    assert _provisional_observer(hgdo, uio) == "HGDO"
