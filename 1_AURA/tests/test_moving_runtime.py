from pathlib import Path

import numpy as np

from aura.combined_runtime_validate import _join_mode
from aura.combined_runtime_node import (
    _bounded_hover_alarm,
    _command_ready,
    _control_mode_hint,
)
from aura.interfaces import FlightModeXY
from aura.moving_runtime import (
    MovingFastDetector,
    MovingRuntimeConfig,
    ReferenceTransitionGate,
    load_moving_runtime_config,
)
from aura.moving_runtime_validate import _join_detections
from aura.tune_detector import FastSample


def _config() -> MovingRuntimeConfig:
    return MovingRuntimeConfig(
        fast_threshold=4.0,
        clear_dwell_s=0.05,
        imu_mean=(0.0, 0.0),
        imu_cholesky=((1.0, 0.0), (0.0, 1.0)),
        warmup_s=0.01,
    )


def test_combined_runtime_requires_velocity_command_only_in_moving():
    assert _command_ready(FlightModeXY.HOVER, False, float("inf"))
    assert _command_ready(FlightModeXY.MOVING, True, 0.05)
    assert not _command_ready(FlightModeXY.MOVING, False, 0.05)
    assert not _command_ready(FlightModeXY.MOVING, True, 0.11)


def test_combined_runtime_selects_mode_from_setpoint_control_type():
    nan = float("nan")

    assert _control_mode_hint([1.0, 2.0], [nan, nan]) is FlightModeXY.HOVER
    assert _control_mode_hint([nan, nan], [0.0, 0.0]) is FlightModeXY.MOVING
    assert _control_mode_hint([nan, nan], [nan, nan]) is None


def test_combined_runtime_bounds_hover_persistent_hold():
    active, last_fast = _bounded_hover_alarm(
        True, 100.0, 70.0, 1.0, float("-inf"), 0.75,
    )
    assert active
    assert last_fast == 1.0
    assert _bounded_hover_alarm(
        True, 0.0, 70.0, 1.75, last_fast, 0.75,
    )[0]
    assert not _bounded_hover_alarm(
        True, 0.0, 70.0, 1.751, last_fast, 0.75,
    )[0]


def test_moving_detector_requires_two_samples_then_latches_and_clears():
    detector = MovingFastDetector(_config())
    detector.update(0.000, (0.0, 0.0), reference_transition=False)
    first = detector.update(0.012, (3.0, 0.0), reference_transition=False)
    triggered = detector.update(0.016, (0.0, 0.0), reference_transition=False)
    held = detector.update(0.040, (0.0, 0.0), reference_transition=False)
    cleared = detector.update(0.080, (0.0, 0.0), reference_transition=False)

    assert not first.wind_active
    assert triggered.wind_active
    assert held.wind_active
    assert not cleared.wind_active


def test_reference_transition_gate_matches_collection_contract():
    gate = ReferenceTransitionGate()
    gate.update(0.0, (0.0, 0.0))
    for timestamp_s in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7):
        gate.update(timestamp_s, (0.0, 0.0))
    assert gate.active(0.4)
    assert not gate.active(0.7)

    gate.update(0.8, (0.2, 0.0))
    assert gate.active(0.8)


def test_reference_transition_gate_is_rate_independent_for_smooth_command():
    gate = ReferenceTransitionGate()
    for index in range(21):
        timestamp_s = index * 0.04
        gate.update(timestamp_s, (timestamp_s * 0.1, 0.0))

    assert not gate.active(0.8)


def test_transition_uses_scaled_threshold_instead_of_suppressing_detection():
    detector = MovingFastDetector(_config())
    detector.update(0.000, (0.0, 0.0), reference_transition=True)
    first = detector.update(
        0.012, (3.0, 0.0), reference_transition=True,
    )
    triggered = detector.update(
        0.016, (0.0, 0.0), reference_transition=True,
    )

    assert not first.wind_active
    assert triggered.wind_active


def test_moving_runtime_loads_only_passed_artifact():
    artifacts = Path(__file__).resolve().parents[1] / "artifacts/current"
    config = load_moving_runtime_config(artifacts)

    assert config.fast_threshold == 90.75892421967913
    assert config.clear_dwell_s == 0.6
    assert config.transition_scale == 2.0


def test_runtime_join_counts_missing_output_as_clear():
    samples = [
        FastSample(
            time_s, np.zeros(2), np.zeros(2), wind,
            "wind_gust", "strong", False, "A", "moving", 0.0,
        )
        for time_s, wind in ((0.0, False), (0.004, True))
    ]

    alarms, coverage = _join_detections(
        [(samples, [100, 200])],
        {"A": {101: (True, True, False)}, "B": {}},
    )

    assert alarms[0][1] == [True, False]
    assert coverage["match_fraction"] == 0.5
    assert coverage["valid_fraction"] == 0.5
    assert coverage["transition_match_fraction"] == 0.5


def test_combined_runtime_reports_wrong_mode_without_hiding_its_alarm():
    samples = [
        FastSample(
            time_s, np.zeros(2), np.zeros(2), True,
            "wind_gust", "strong", False, "A", "moving", 0.0,
        )
        for time_s in (0.0, 0.004)
    ]

    alarms, coverage = _join_mode(
        [(samples, [100, 200])],
        {
            "A": {
                100: (True, True, FlightModeXY.HOVER, False),
                200: (True, True, FlightModeXY.MOVING, False),
            },
            "B": {},
        },
        FlightModeXY.MOVING,
        {
            ("A", "moving"): (
                [0.0, 0.004],
                [FlightModeXY.MOVING, FlightModeXY.MOVING],
            ),
        },
    )

    assert alarms[0][1] == [True, True]
    assert coverage["match_fraction"] == 1.0
    assert coverage["mode_match_fraction"] == 0.5
    assert coverage["valid_fraction"] == 1.0
